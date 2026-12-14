"""Pose of the virtual formation robot: the leader's localization plus a rigid offset.

~/fix stores the offset leader base -> panel centre, from the leader's panel detection (or from
ground truth with use_ground_truth). Afterwards TF map -> formation/base_link and /formation/odom
follow the leader.
"""
import math

import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from duopal_coordination.geometry import pose_matrix, roll_pitch_yaw, tf_matrix, wrap

FRAME = 'formation/base_link'


class FormationPose(Node):
    def __init__(self):
        super().__init__('formation_pose', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.leader = self.declare_parameter('leader', 'tiago_1').value
        self.offset = None
        self.base = self.panel = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/formation/odom', 10)
        # base and panel are in one frame: the leader's odom, or the world.
        if self.declare_parameter('use_ground_truth', False).value:
            self.create_subscription(PoseArray, f'/{self.leader}/ground_truth',
                                     lambda m: setattr(self, 'base', pose_matrix(m.poses[0])), 1)
            self.create_subscription(PoseArray, '/glass_panel/pose',
                                     lambda m: setattr(self, 'panel', pose_matrix(m.poses[0])), 1)
        else:
            self.create_subscription(
                PoseStamped, f'/{self.leader}/perception/panel',
                lambda m: setattr(self, 'panel', pose_matrix(m.pose)),
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.create_subscription(
                Odometry, f'/{self.leader}/mobile_base_controller/odometry',
                lambda m: setattr(self, 'base', pose_matrix(m.pose.pose)), 10)
        self.create_subscription(Odometry, f'/{self.leader}/mobile_base_controller/odometry',
                                 self.on_odometry, 10)
        self.create_service(Trigger, '~/fix', self.on_fix)
        self.create_timer(0.02, self.tick)

    def on_fix(self, request, response):
        if self.base is None or self.panel is None:
            response.message = 'no leader or panel pose yet'
            return response
        relative = pose_matrix_inverse(self.base) @ self.panel
        yaw = roll_pitch_yaw(relative)[2]
        if abs(yaw) > math.pi / 2:
            yaw = wrap(yaw + math.pi)
        self.offset = (float(relative[0, 3]), float(relative[1, 3]), yaw)
        response.success = True
        response.message = 'panel centre in %s: x %.3f m, y %.3f m, yaw %.2f deg' % (
            self.leader, self.offset[0], self.offset[1], math.degrees(yaw))
        return response

    def tick(self):
        if self.offset is None:
            return
        try:
            tf = self.buffer.lookup_transform('map', f'{self.leader}/base_footprint', Time())
        except TransformException:
            return
        leader = tf_matrix(tf)
        yaw = roll_pitch_yaw(leader)[2]
        x, y, offset_yaw = self.offset
        out = TransformStamped()
        out.header.stamp = tf.header.stamp
        out.header.frame_id = 'map'
        out.child_frame_id = FRAME
        out.transform.translation.x = float(leader[0, 3] + math.cos(yaw) * x - math.sin(yaw) * y)
        out.transform.translation.y = float(leader[1, 3] + math.sin(yaw) * x + math.cos(yaw) * y)
        out.transform.rotation.z = math.sin((yaw + offset_yaw) / 2)
        out.transform.rotation.w = math.cos((yaw + offset_yaw) / 2)
        self.broadcaster.sendTransform(out)

    def on_odometry(self, msg):
        if self.offset is None:
            return
        # Velocity of the panel centre, a point fixed to the leader, in the formation frame.
        x, y, yaw = self.offset
        v, w = msg.twist.twist.linear, msg.twist.twist.angular.z
        vx, vy = v.x - w * y, v.y + w * x
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'map'
        out.child_frame_id = FRAME
        out.twist.twist.linear.x = math.cos(yaw) * vx + math.sin(yaw) * vy
        out.twist.twist.linear.y = -math.sin(yaw) * vx + math.cos(yaw) * vy
        out.twist.twist.angular.z = w
        self.odom_pub.publish(out)


def pose_matrix_inverse(m):
    out = m.copy()
    out[:3, :3] = m[:3, :3].T
    out[:3, 3] = -m[:3, :3].T @ m[:3, 3]
    return out


def main():
    rclpy.init()
    node = FormationPose()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
