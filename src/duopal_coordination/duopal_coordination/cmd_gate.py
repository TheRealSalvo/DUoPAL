"""Relays coop/cmd_vel to the base; sends zero when the panel is broken, the input stops or
another robot is tracked closer than the e-stop distance."""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from std_msgs.msg import Bool

from duopal_coordination.fragility_monitor import LATCHED
from duopal_interfaces.msg import TrackedAgents


class CmdGate(Node):
    def __init__(self):
        super().__init__('cmd_gate', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.timeout = self.declare_parameter('timeout_s', 0.2).value
        # 0 disables the e-stop from the tracks.
        self.estop_distance = self.declare_parameter('estop_distance', 0.0).value
        self.broken = False
        self.close_until = 0.0
        self.last_input = None
        self.pub = self.create_publisher(Twist, 'mobile_base_controller/reference_unstamped', 10)
        self.create_subscription(Twist, 'coop/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Bool, '/panel_monitor/broken', self.on_broken, LATCHED)
        self.create_subscription(TrackedAgents, 'traffic/tracks', self.on_tracks, 10)
        self.create_timer(0.02, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def stopped(self):
        return self.broken or self.now() < self.close_until

    def on_tracks(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if any(a.clearance < self.estop_distance for a in msg.agents):
            self.close_until = stamp + 0.5
            if self.stopped():
                self.pub.publish(Twist())

    def on_cmd(self, msg):
        self.last_input = self.now()
        if not self.stopped():
            self.pub.publish(msg)

    def on_broken(self, msg):
        self.broken = msg.data
        if self.broken:
            self.pub.publish(Twist())

    def tick(self):
        if self.stopped() or self.last_input is None or self.now() - self.last_input > self.timeout:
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
