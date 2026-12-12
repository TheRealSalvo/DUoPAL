import argparse
import math
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ListControllers
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM_JOINTS = [f'arm_{i}_joint' for i in range(1, 8)]
POSTURE_MOVE_S = 6
POSTURE_TOLERANCE = 0.02
TRAJECTORY_CONTROLLER = 'arm_controller'


class Arm:
    """Holding: the controller is active and the arm joints have stayed in place for settle_s.

    With a posture, the arm is first sent there and must also have reached it.
    """

    def __init__(self, node, ns, controller, tolerance, settle_s, posture=None):
        self.controller, self.tolerance, self.settle_s = controller, tolerance, settle_s
        self.posture = posture
        self.error = None
        if controller == TRAJECTORY_CONTROLLER:
            self.goal_pub = node.create_publisher(
                JointTrajectory, f'/{ns}/{controller}/joint_trajectory', 10)
        else:
            self.goal_pub = node.create_publisher(
                JointTrajectoryPoint, f'/{ns}/{controller}/joint_goal', 10)
        self.active = False
        self.anchor = None
        self.holding = False
        self.sent = None
        self.request = None
        self.client = node.create_client(ListControllers,
                                         f'/{ns}/controller_manager/list_controllers')
        node.create_subscription(JointState, f'/{ns}/joint_states', self.on_joints, 10)

    def poll(self):
        if self.active or not self.client.service_is_ready():
            return
        if self.request is None:
            self.request = self.client.call_async(ListControllers.Request())
        elif self.request.done():
            self.active = any(c.name == self.controller and c.state == 'active'
                              for c in self.request.result().controller)
            self.request = None

    def on_joints(self, msg):
        q = [p for n, p in sorted(zip(msg.name, msg.position)) if n in ARM_JOINTS]
        if not self.active or not q:
            return
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        if self.anchor is None or max(abs(a - b) for a, b in zip(q, self.anchor[1])) > self.tolerance:
            self.anchor = (t, q)
        self.holding = t - self.anchor[0] >= self.settle_s
        if self.posture is None:
            return
        self.error = max(abs(a - b) for a, b in zip(q, self.posture))
        if self.error > POSTURE_TOLERANCE:
            self.holding = False
            if self.goal_pub.get_subscription_count() and (
                    self.sent is None or t - self.sent > 2 * POSTURE_MOVE_S):
                self.sent = t
                self.send()

    def send(self):
        point = JointTrajectoryPoint(positions=self.posture,
                                     time_from_start=Duration(sec=POSTURE_MOVE_S))
        if self.controller == TRAJECTORY_CONTROLLER:
            point = JointTrajectory(joint_names=ARM_JOINTS, points=[point])
        self.goal_pub.publish(point)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--controller', required=True)
    parser.add_argument('--namespaces', nargs='+', required=True)
    parser.add_argument('--tolerance', type=float, default=0.002)
    parser.add_argument('--settle', type=float, default=1.0)
    parser.add_argument('--timeout', type=float, default=300.0)
    parser.add_argument('--posture', type=float, nargs=7)
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    rclpy.init()
    node = rclpy.create_node('wait_controllers')
    arms = {ns: Arm(node, ns, args.controller, args.tolerance, args.settle, args.posture)
            for ns in args.namespaces}
    deadline = time.time() + args.timeout
    while rclpy.ok() and time.time() < deadline and not all(a.holding for a in arms.values()):
        for arm in arms.values():
            arm.poll()
        rclpy.spin_once(node, timeout_sec=0.1)
    pending = [ns for ns, a in arms.items() if not a.holding]
    if pending:
        node.get_logger().error(f'arm not holding in {pending}')
    else:
        node.get_logger().info(f'arms holding: {list(arms)}')
    for ns, arm in arms.items():
        if arm.error is not None:
            node.get_logger().info(f'{ns} arm pose error {math.degrees(arm.error):.2f} deg (max joint)')
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(1 if pending else 0)
