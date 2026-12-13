"""Relays coop/cmd_vel to the base; sends zero when the panel is broken, the input stops or
another robot is tracked closer than the e-stop distance, except for a slow motion away from it.
The speed is capped by the clearance to a tracked robot; in carrying mode the tracks are ignored."""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from std_msgs.msg import Bool, String

from duopal_coordination.fragility_monitor import LATCHED
from duopal_interfaces.msg import TrackedAgents
from duopal_traffic.geometry import proximity_speed


class CmdGate(Node):
    def __init__(self):
        super().__init__('cmd_gate', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.timeout = self.declare_parameter('timeout_s', 0.2).value
        # 0 disables the e-stop from the tracks.
        self.estop_distance = self.declare_parameter('estop_distance', 0.0).value
        self.retreat_speed = self.declare_parameter('retreat_speed', 0.1).value
        # A full distance of 0 disables the proximity speed limit.
        self.slow = (self.declare_parameter('slow_full_distance', 0.0).value,
                     self.declare_parameter('slow_distance', 1.0).value)
        self.speeds = (self.declare_parameter('full_speed', 0.3).value,
                       self.declare_parameter('slow_speed', 0.1).value)
        self.carrying = False
        self.cap, self.cap_until = math.inf, 0.0
        self.broken = False
        self.close_until = 0.0
        self.bearings = []
        self.retreating = False
        self.last_input = None
        self.pub = self.create_publisher(Twist, 'mobile_base_controller/reference_unstamped', 10)
        self.create_subscription(Twist, 'coop/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Bool, '/panel_monitor/broken', self.on_broken, LATCHED)
        self.create_subscription(TrackedAgents, 'traffic/tracks', self.on_tracks, 10)
        self.create_subscription(String, 'traffic/mode', self.on_mode, LATCHED)
        self.create_timer(0.02, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def stopped(self):
        return self.broken or self.now() < self.close_until

    def retreat(self, msg):
        """A pure translation, slow and within 55 degrees of straight away from every close robot."""
        speed = math.hypot(msg.linear.x, msg.linear.y)
        if not 1e-3 < speed <= self.retreat_speed + 0.005 or abs(msg.angular.z) > 0.02:
            return False
        course = math.atan2(msg.linear.y, msg.linear.x)
        return bool(self.bearings) and all(
            math.cos(course - bearing - math.pi) >= math.cos(math.radians(55))
            for bearing in self.bearings)

    def on_mode(self, msg):
        self.carrying = msg.data == 'carrying'
        if self.carrying:
            self.close_until = self.cap_until = 0.0

    def limited(self, msg):
        """The command, scaled as a whole so that its speed respects the proximity cap."""
        speed = math.hypot(msg.linear.x, msg.linear.y)
        if self.now() >= self.cap_until or speed <= self.cap:
            return msg
        k = self.cap / speed
        out = Twist()
        out.linear.x, out.linear.y = k * msg.linear.x, k * msg.linear.y
        out.angular.z = k * msg.angular.z
        return out

    def on_tracks(self, msg):
        if self.carrying:
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if self.slow[0] > 0 and msg.agents:
            gap = min(a.clearance for a in msg.agents)
            if gap < self.slow[0]:
                self.cap = proximity_speed(gap, *self.slow, *self.speeds)
                self.cap_until = stamp + 0.5
        close = [a.bearing for a in msg.agents if a.clearance < self.estop_distance]
        if close:
            self.bearings, self.close_until = close, stamp + 0.5
            if self.stopped() and not self.retreating:
                self.pub.publish(Twist())

    def on_cmd(self, msg):
        self.last_input = self.now()
        self.retreating = not self.broken and self.stopped() and self.retreat(msg)
        if not self.stopped() or self.retreating:
            self.pub.publish(self.limited(msg))

    def on_broken(self, msg):
        self.broken = msg.data
        if self.broken:
            self.pub.publish(Twist())

    def tick(self):
        stale = self.last_input is None or self.now() - self.last_input > self.timeout
        if stale or (self.stopped() and not (self.retreating and not self.broken)):
            self.retreating = False
            self.pub.publish(Twist())


def main():
    rclpy.init()
    node = CmdGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
