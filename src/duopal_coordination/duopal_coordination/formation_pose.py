"""Pose of the virtual formation robot: the leader's localization plus the panel centre in its base.

~/fix is called when the panel has just been attached: it stores the panel centre in the leader's
wrist frame, from the leader's panel detection (or from ground truth with use_ground_truth).
Afterwards the offset follows the wrist through the leader's forward kinematics; it is published on
/formation/offset, and TF map -> formation/base_link and /formation/odom follow the leader.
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

from duopal_coordination.geometry import pose_matrix, roll_pitch_yaw, tf_matrix

FRAME = 'formation/base_link'


class FormationPose(Node):
    def __init__(self):
        super().__init__('formation_pose', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.leader = self.declare_parameter('leader', 'tiago_1').value
        self.grasp = None
        self.offset = None
        self.base = self.panel = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/formation/odom', 10)
        self.offset_pub = self.create_publisher(PoseStamped, '/formation/offset', 10)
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
        try:
            wrist = self.wrist()
        except TransformException as e:
            response.message = str(e)
            return response
        relative = pose_matrix_inverse(self.base) @ self.panel
        # The panel is symmetric: the heading closest to the leader's.
        if abs(roll_pitch_yaw(relative)[2]) > math.pi / 2:
            relative[:3, :2] = -relative[:3, :2]
        self.grasp = pose_matrix_inverse(wrist) @ relative
        self.update_offset()
        response.success = True
        response.message = 'panel centre in %s: x %.3f m, y %.3f m, yaw %.2f deg' % (
            self.leader, self.offset[0], self.offset[1], math.degrees(self.offset[2]))
        return response

    def wrist(self):
        return tf_matrix(self.buffer.lookup_transform(
            f'{self.leader}/base_footprint', f'{self.leader}/wrist_ft_link', Time()))

    def update_offset(self):
        """Panel centre in the leader's base (x, y, yaw) for the present arm configuration."""
        self.offset = panel_offset(self.wrist(), self.grasp)
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f'{self.leader}/base_footprint'
        msg.pose.position.x, msg.pose.position.y = self.offset[0], self.offset[1]
        msg.pose.orientation.z = math.sin(self.offset[2] / 2)
        msg.pose.orientation.w = math.cos(self.offset[2] / 2)
        self.offset_pub.publish(msg)

    def tick(self):
        if self.grasp is None:
            return
        try:
            self.update_offset()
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
        v, w = msg.twist.twist.linear, msg.twist.twist.angular.z
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'map'
        out.child_frame_id = FRAME
        (out.twist.twist.linear.x, out.twist.twist.linear.y,
         out.twist.twist.angular.z) = offset_velocity(self.offset, (v.x, v.y, w))
        self.odom_pub.publish(out)


def panel_offset(wrist, grasp):
    """(x, y, yaw) of the panel centre in the leader base: wrist pose times the fixed grasp."""
    panel = wrist @ grasp
    return float(panel[0, 3]), float(panel[1, 3]), roll_pitch_yaw(panel)[2]


def offset_velocity(offset, velocity):
    """Twist of the frame at offset on the leader, in that frame, from the leader's twist."""
    x, y, yaw = offset
    vx, vy, w = velocity
    vx, vy = vx - w * y, vy + w * x
    return (math.cos(yaw) * vx + math.sin(yaw) * vy,
            -math.sin(yaw) * vx + math.cos(yaw) * vy, float(w))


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
