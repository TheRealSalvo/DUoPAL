"""/<ns>/approach: own Nav2 to the pre-slot with the arm tucked, arm to carry pose #2, panel and
station detection at the pre-slot, straight drive into the slot and correction on the marker."""
import math
import time

import numpy as np
import rclpy
from controller_manager_msgs.srv import SwitchController
from geometry_msgs.msg import PoseArray, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint
from action_msgs.msg import GoalStatus

from duopal_coordination.dual_carry_test import Q_CARRY
from duopal_coordination.geometry import pose_matrix, roll_pitch_yaw, tf_matrix, wrap
from duopal_coordination.single_grasp_test import CART_CTRL, JOINT_CTRL, duration
from duopal_coordination.stations import PRE_SLOT, compose, panel_in_slot, slot_pose
from duopal_description.urdf_tools import ARM_TUCK
from duopal_interfaces.action import Approach
from duopal_interfaces.msg import ArmControllerState
from duopal_mission.common import (CORRECTION_GOAL, CORRECTION_SPEED, CORRECTION_TURN, Mission,
                                   clip, error_to, goal_pose, planar, pose_error, spin)
from duopal_traffic.worlds import world_config

ARM_MOVE_S = 6.0
# Slot errors above which the robot corrects (#69).
CORRECTION_LIMITS = (0.05, math.radians(2.0))
# Tighter at the pre-slot, so that the straight drive ends in the slot.
PRE_LIMITS = (0.02, math.radians(1.0))
# Distance to the pre-slot below which a repeated approach does not navigate again.
AT_PRE_SLOT = 0.15


class Robot:
    def __init__(self, node, ns):
        self.ns = ns
        self.base = None
        self.q = None
        node.create_subscription(PoseArray, f'/{ns}/ground_truth',
                                 lambda m: setattr(self, 'base', pose_matrix(m.poses[0])), 1)
        node.create_subscription(ArmControllerState, f'/{ns}/{JOINT_CTRL}/state',
                                 lambda m: setattr(self, 'q', np.array(m.q)), 1)
        self.coop_pub = node.create_publisher(Twist, f'/{ns}/coop/cmd_vel', 10)
        self.joint_pub = node.create_publisher(
            JointTrajectoryPoint, f'/{ns}/{JOINT_CTRL}/joint_goal', 10)
        self.switch = node.create_client(SwitchController,
                                         f'/{ns}/controller_manager/switch_controller')


class ApproachServer(Node, Mission):
    def __init__(self):
        super().__init__('approach_server', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.ns = self.get_namespace().strip('/')
        self.config = world_config(self.declare_parameter('world', 'duopal_room.sdf').value)
        self.perceived = not self.declare_parameter('use_ground_truth', False).value
        self.robot = Robot(self, self.ns)
        self.robots = [self.robot]
        self.panel = None
        self.create_subscription(PoseArray, '/glass_panel/pose',
                                 lambda m: setattr(self, 'panel', pose_matrix(m.poses[0])), 1)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.nav = ActionClient(self, NavigateToPose, f'/{self.ns}/navigate_to_pose')
        self.nav_handle = None
        self.remaining = 0.0
        self.init_mission()
        self.serve(Approach, 'approach', self.execute)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def log(self, text):
        self.get_logger().info(f'[{self.now():8.2f}] {text}')

    def check_break(self):
        self.check_cancel()

    def sleep(self, dt):
        t0 = self.now()
        end = time.time() + 40.0 * dt + 20.0
        while self.now() - t0 < dt and time.time() < end:
            self.check_break()
            time.sleep(0.01)

    def wait_for(self, cond, timeout, what=None):
        end = time.time() + timeout
        while not cond() and time.time() < end:
            self.check_break()
            time.sleep(0.02)
        ok = cond()
        if not ok and what:
            raise RuntimeError(f'timeout waiting for {what}')
        return ok

    def call(self, client, request, timeout=30.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'service {client.srv_name} unavailable')
        future = client.call_async(request)
        end = time.time() + timeout
        while not future.done() and time.time() < end:
            time.sleep(0.01)
        if not future.done():
            raise RuntimeError(f'service {client.srv_name} timed out')
        return future.result()

    def safe_stop(self):
        if self.nav_handle is not None:
            self.nav_handle.cancel_goal_async()
            self.nav_handle = None
        for _ in range(5):
            self.publish_velocity(self.robot, (0.0, 0.0, 0.0))
            time.sleep(0.02)

    def phase(self, name, distance=0.0):
        self.log(name)
        self.feedback(Approach, phase=name, distance_remaining=float(distance))

    def map_pose(self):
        m = tf_matrix(self.buffer.lookup_transform('map', f'{self.ns}/base_footprint',
                                                   rclpy.time.Time()))
        return float(m[0, 3]), float(m[1, 3]), roll_pitch_yaw(m)[2]

    def arm(self, q):
        """Joint move of the arm, from whichever impedance controller holds it."""
        if self.robot.q is not None and np.abs(self.robot.q - q).max() < 0.03:
            return
        self.robot.joint_pub.publish(JointTrajectoryPoint(
            positions=[float(v) for v in q], time_from_start=duration(ARM_MOVE_S)))
        self.sleep(ARM_MOVE_S)
        self.wait_for(lambda: np.abs(self.robot.q - q).max() < 0.03, 30.0, 'arm pose')
        self.sleep(1.0)

    def hold_joints(self):
        """Back to the joint controller, if an interrupted grasp left the Cartesian one."""
        self.robot.q = None
        if self.wait_for(lambda: self.robot.q is not None, 3.0):
            return
        request = SwitchController.Request(
            deactivate_controllers=[CART_CTRL], activate_controllers=[JOINT_CTRL],
            strictness=SwitchController.Request.STRICT)
        if not self.call(self.robot.switch, request).ok:
            raise RuntimeError('controller switch failed')
        self.wait_for(lambda: self.robot.q is not None, 10.0, 'joint state')

    def navigate(self, goal):
        if not self.nav.wait_for_server(timeout_sec=60.0):
            raise RuntimeError('no navigator')
        self.remaining = 0.0

        def on_feedback(message):
            self.remaining = message.feedback.distance_remaining
            self.feedback(Approach, phase='navigate', distance_remaining=float(self.remaining))
        # The navigator refuses goals for a moment after its activation.
        for _ in range(20):
            handle = self.wait_future(self.nav.send_goal_async(
                NavigateToPose.Goal(pose=goal_pose(*goal)), feedback_callback=on_feedback),
                30.0, 'navigation goal')
            if handle.accepted:
                break
            self.sleep(1.0)
        else:
            raise RuntimeError('navigation goal rejected')
        self.nav_handle = handle
        result = handle.get_result_async()
        self.wait_for(result.done, 3000.0, 'navigation result')
        self.nav_handle = None
        if result.result().status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'navigation failed, status {result.result().status}')

    def station_target(self, station, back):
        """Slot (or a pose behind it) in the odom frame from the marker detection."""
        seen = self.seen_station[self.ns][0]
        return compose(compose(seen, self.config['slots'][self.ns]), (-back, 0.0, 0.0))

    def slot_error(self, station):
        """Translation (base frame) and rotation that would put the robot in its slot."""
        if self.perceived:
            dx, dy, yaw = error_to(planar(self.odom[self.ns]), self.station_target(station, 0.0))
            return np.array([dx, dy]), yaw
        panel = np.linalg.inv(self.robot.base) @ self.panel
        yaw = roll_pitch_yaw(panel)[2]
        if abs(yaw) > math.pi / 2:
            yaw = wrap(yaw + math.pi)
        c, s = math.cos(yaw), math.sin(yaw)
        wanted = panel_in_slot(self.config, self.ns)
        shift = panel[:2, 3] - np.array([c * wanted[0] - s * wanted[1],
                                         s * wanted[0] + c * wanted[1]])
        return shift, yaw

    def approach_pose(self, error, limits, timeout=30.0):
        """Local holonomic correction until error() = (shift, yaw) is small, if above limits."""
        shift, yaw = error()
        if np.linalg.norm(shift) <= limits[0] and abs(yaw) <= limits[1]:
            return False

        def command():
            shift, yaw = error()
            distance = float(np.linalg.norm(shift))
            if distance < CORRECTION_GOAL[0] and abs(yaw) < CORRECTION_GOAL[1]:
                return None
            k = min(1.0, CORRECTION_SPEED / max(distance, 1e-6))
            return (k * shift[0], k * shift[1], clip(yaw, CORRECTION_TURN))
        self.move_bases({self.ns: command}, timeout)
        self.sleep(1.0)
        return True

    def execute(self, request, result, report):
        station = request.station
        if station not in self.config['stations']:
            raise RuntimeError(f'unknown station {station}')
        self.wait_for(lambda: self.ns in self.odom, 60.0, 'odometry')
        self.hold_joints()
        pre = compose(slot_pose(self.config, station, self.ns), (-PRE_SLOT, 0.0, 0.0))
        at_slot = slot_pose(self.config, station, self.ns)
        self.wait_for(lambda: self.buffer.can_transform('map', f'{self.ns}/base_footprint',
                                                        rclpy.time.Time()), 60.0, 'localization')
        here = self.map_pose()
        if math.dist(here[:2], at_slot[:2]) < AT_PRE_SLOT:
            self.phase('leave_slot')
            self.move_bases({self.ns: self.straight(self.robot, -PRE_SLOT)}, 30.0)
            here = self.map_pose()
        if math.dist(here[:2], pre[:2]) > AT_PRE_SLOT:
            self.phase('tuck')
            self.arm(np.array(ARM_TUCK))
            self.phase('navigate')
            self.navigate(pre)
            self.sleep(1.0)
        self.phase('carry_pose')
        self.arm(Q_CARRY)
        if self.perceived:
            self.phase('detect_at_pre_slot')
            report['panel_detection'] = self.detect('panel', station, self.robots)[self.ns]
            report['station_at_pre_slot'] = self.detect('station', station, self.robots)[self.ns]
            self.phase('align_at_pre_slot')
            target = self.station_target(station, PRE_SLOT)

            def error():
                dx, dy, yaw = error_to(planar(self.odom[self.ns]), target)
                return np.array([dx, dy]), yaw
            report['aligned_at_pre_slot'] = self.approach_pose(error, PRE_LIMITS)
        self.phase('drive_in', PRE_SLOT)
        self.move_bases({self.ns: self.straight(self.robot, PRE_SLOT)}, 30.0)
        self.sleep(1.0)
        if self.perceived:
            # A marker hidden at the slot leaves the pose from the pre-slot, held by odometry.
            report['station_at_slot'] = self.detect('station', station, self.robots,
                                                    required=False)[self.ns]
        self.phase('correct')
        report['corrected'] = self.approach_pose(lambda: self.slot_error(station), CORRECTION_LIMITS)
        shift, yaw = self.slot_error(station)
        result.slot_error_cm = round(100 * float(np.linalg.norm(shift)), 2)
        result.slot_error_deg = round(math.degrees(yaw), 2)
        if self.robot.base is not None:
            base = (self.robot.base[0, 3], self.robot.base[1, 3],
                    roll_pitch_yaw(self.robot.base)[2])
            report['slot_error_true'] = pose_error(base, at_slot)
        result.message = 'in the slot'


def main():
    rclpy.init()
    spin(ApproachServer())
