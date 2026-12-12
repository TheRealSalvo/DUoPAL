"""Drives the omni base through waypoints on ground truth: turn towards the next one, then go."""
import argparse
import math
import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseArray, Twist
from rclpy.node import Node
from rclpy.parameter import Parameter

TURN_SPEED = 0.5
YAW_TOLERANCE = 0.05
POSITION_TOLERANCE = 0.05


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clip(v, limit):
    return max(-limit, min(limit, v))


class DriveRoute(Node):
    def __init__(self, ns, waypoints, speed):
        super().__init__('drive_route', namespace=ns, parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.waypoints, self.speed = list(waypoints), speed
        self.pose = None
        self.heading = None
        self.turning = True
        self.pub = self.create_publisher(Twist, 'mobile_base_controller/reference_unstamped', 10)
        self.create_subscription(PoseArray, 'ground_truth', self.on_pose, 1)
        self.create_timer(0.05, self.step)

    def on_pose(self, msg):
        p, q = msg.poses[0].position, msg.poses[0].orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = p.x, p.y, yaw

    def step(self):
        if self.pose is None or not self.waypoints:
            return
        x, y, yaw = self.pose
        dx, dy = self.waypoints[0][0] - x, self.waypoints[0][1] - y
        distance = math.hypot(dx, dy)
        if distance < POSITION_TOLERANCE:
            self.get_logger().info(f'reached {self.waypoints.pop(0)}')
            self.turning, self.heading = True, None
            self.pub.publish(Twist())
            return
        if self.heading is None:
            self.heading = math.atan2(dy, dx)
        error = wrap(self.heading - yaw)
        cmd = Twist()
        cmd.angular.z = clip(1.5 * error, TURN_SPEED)
        self.turning = self.turning and abs(error) > YAW_TOLERANCE
        if not self.turning:
            v = min(self.speed, distance) / distance
            cmd.linear.x = v * (math.cos(yaw) * dx + math.sin(yaw) * dy)
            cmd.linear.y = v * (-math.sin(yaw) * dx + math.cos(yaw) * dy)
        self.pub.publish(cmd)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--ns', default='tiago_1')
    parser.add_argument('--speed', type=float, default=0.2)
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    path = os.path.join(get_package_share_directory('duopal_bringup'), 'config', 'room.yaml')
    with open(path) as f:
        waypoints = yaml.safe_load(f)['mapping_route']
    rclpy.init()
    node = DriveRoute(args.ns, waypoints, args.speed)
    try:
        while rclpy.ok() and node.waypoints:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.get_logger().info('route finished')
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
