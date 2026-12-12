"""Relays coop/cmd_vel to the base; sends zero when the panel is broken or the input stops."""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool

from duopal_coordination.fragility_monitor import LATCHED


class CmdGate(Node):
    def __init__(self):
        super().__init__('cmd_gate', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.timeout = self.declare_parameter('timeout_s', 0.2).value
        self.broken = False
        self.last_input = None
        self.pub = self.create_publisher(Twist, 'mobile_base_controller/reference_unstamped', 10)
        self.create_subscription(Twist, 'coop/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Bool, '/panel_monitor/broken', self.on_broken, LATCHED)
        self.create_timer(0.02, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, msg):
        self.last_input = self.now()
        if not self.broken:
            self.pub.publish(msg)

    def on_broken(self, msg):
        self.broken = msg.data
        if self.broken:
            self.pub.publish(Twist())

    def tick(self):
        if self.broken or self.last_input is None or self.now() - self.last_input > self.timeout:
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
