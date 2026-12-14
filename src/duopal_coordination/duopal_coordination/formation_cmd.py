"""Converts the velocity of the formation robot into the leader's base command."""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from duopal_coordination.formation_pose import FRAME
from duopal_coordination.geometry import roll_pitch_yaw, tf_matrix


class FormationCmd(Node):
    def __init__(self):
        super().__init__('formation_cmd', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.leader = self.declare_parameter('leader', 'tiago_1').value
        self.max_linear = self.declare_parameter('max_linear', 0.1).value
        self.max_angular = self.declare_parameter('max_angular', 0.05).value
        # Limit on the speed of either base, which turning adds to.
        self.max_base = self.declare_parameter('max_base_speed', 0.13).value
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pub = self.create_publisher(Twist, f'/{self.leader}/coop/cmd_vel', 10)
        self.create_subscription(Twist, '/formation/cmd_vel', self.on_cmd, 10)

    def on_cmd(self, msg):
        try:
            tf = self.buffer.lookup_transform(FRAME, f'{self.leader}/base_footprint', Time())
        except TransformException:
            return
        t = tf_matrix(tf)
        out = Twist()
        out.linear.x, out.linear.y, out.angular.z = leader_velocity(
            (msg.linear.x, msg.linear.y, msg.angular.z), (t[0, 3], t[1, 3], roll_pitch_yaw(t)[2]),
            (self.max_linear, self.max_angular, self.max_base))
        self.pub.publish(out)


def leader_velocity(command, leader, limits):
    """Leader base velocity (vx, vy, wz) for a twist of the formation frame.

    leader: (x, y, yaw) of the leader base in the formation frame; limits: speed and turn rate of
    the formation, speed of either base.
    """
    vx, vy, w = command
    rx, ry, yaw = leader
    max_linear, max_angular, max_base = limits
    speed = math.hypot(vx, vy)
    k = min(1.0, max_linear / max(speed, 1e-9), max_angular / max(abs(w), 1e-9))
    vx, vy, w = k * vx, k * vy, k * w
    # The leader and, on the opposite side of the centre, the follower.
    fastest = max(math.hypot(vx - w * s * ry, vy + w * s * rx) for s in (1.0, -1.0))
    k = min(1.0, max_base / max(fastest, 1e-9))
    vx, vy, w = k * vx, k * vy, k * w
    lx, ly = vx - w * ry, vy + w * rx
    return (float(math.cos(yaw) * lx + math.sin(yaw) * ly),
            float(-math.sin(yaw) * lx + math.cos(yaw) * ly), float(w))


def main():
    rclpy.init()
    node = FormationCmd()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
