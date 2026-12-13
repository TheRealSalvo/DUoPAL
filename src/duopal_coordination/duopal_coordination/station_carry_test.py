"""Station-to-station carry: staging into the station-A slots, grasp and lift."""
import argparse
import json
import math
import os
import threading
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from trajectory_msgs.msg import JointTrajectoryPoint

from duopal_coordination.dual_carry_test import Q_CARRY, ROBOTS, Broken, DualCarry
from duopal_coordination.geometry import roll_pitch_yaw, wrap
from duopal_coordination.single_grasp_test import JOINT_CTRL, duration
from duopal_coordination.stations import PRE_SLOT, panel_in_slot
from duopal_traffic.worlds import world_config

ARM_MOVE_S = 6.0
DRIVE_SPEED = 0.1
CORRECTION_SPEED, CORRECTION_TURN = 0.05, 0.1
CORRECTION_LIMITS = (0.05, math.radians(2.0))
CORRECTION_GOAL = (0.01, math.radians(0.5))


def clip(value, limit):
    return max(-limit, min(limit, value))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class StationCarry(DualCarry):
    def __init__(self, args):
        super().__init__(args)
        self.config = world_config('duopal_room.sdf')
        self.odom = {}
        self.joint_pubs = {}
        for robot in self.robots:
            ns = robot.ns
            self.create_subscription(
                Odometry, f'/{ns}/mobile_base_controller/odometry',
                lambda m, ns=ns: self.odom.__setitem__(ns, m.pose.pose), 1)
            self.joint_pubs[ns] = self.create_publisher(
                JointTrajectoryPoint, f'/{ns}/{JOINT_CTRL}/joint_goal', 10)

    def world_torso(self, robot):
        # The grasp uses the panel pose relative to the robot (ground truth for perception).
        return robot.base @ robot.base_to_torso

    def move_bases(self, commands, timeout):
        """Publishes each robot's (vx, vy, wz) until its command function returns None."""
        pending = dict(commands)
        end = self.now() + timeout
        wall = time.time() + 20.0 * timeout + 30.0
        while pending:
            self.check_break()
            if self.now() > end or time.time() > wall:
                raise RuntimeError(f'base motion timed out: {list(pending)}')
            for robot in self.robots:
                if robot.ns not in pending:
                    continue
                v = pending[robot.ns]()
                self.publish_velocity(robot, v or (0.0, 0.0, 0.0))
                if v is None:
                    del pending[robot.ns]
            time.sleep(0.02)

    def publish_velocity(self, robot, velocity):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = map(float, velocity)
        robot.coop_pub.publish(msg)

    def straight(self, robot, distance):
        """Command function: straight along the current heading by odometry."""
        start = self.odom[robot.ns]
        x0, y0, yaw0 = start.position.x, start.position.y, yaw_of(start.orientation)
        sign = math.copysign(1.0, distance)

        def command():
            p = self.odom[robot.ns]
            dx, dy = p.position.x - x0, p.position.y - y0
            along = dx * math.cos(yaw0) + dy * math.sin(yaw0)
            across = -dx * math.sin(yaw0) + dy * math.cos(yaw0)
            left = sign * (distance - along)
            if left < 0.003:
                return None
            yaw = wrap(yaw_of(p.orientation) - yaw0)
            return (sign * min(DRIVE_SPEED, max(left, 0.02)), clip(-across, 0.03),
                    clip(-yaw, 0.1))
        return command

    def slot_error(self, robot):
        """Translation (base frame) and rotation that would put the robot in its slot."""
        panel = np.linalg.inv(robot.base) @ self.panel
        yaw = roll_pitch_yaw(panel)[2]
        if abs(yaw) > math.pi / 2:
            yaw = wrap(yaw + math.pi)
        c, s = math.cos(yaw), math.sin(yaw)
        wanted = panel_in_slot(self.config, robot.ns)
        shift = panel[:2, 3] - np.array([c * wanted[0] - s * wanted[1],
                                         s * wanted[0] + c * wanted[1]])
        return shift, yaw

    def correction(self, robot):
        def command():
            shift, yaw = self.slot_error(robot)
            distance = float(np.linalg.norm(shift))
            if distance < CORRECTION_GOAL[0] and abs(yaw) < CORRECTION_GOAL[1]:
                return None
            k = min(1.0, CORRECTION_SPEED / max(distance, 1e-6))
            return (k * shift[0], k * shift[1], clip(yaw, CORRECTION_TURN))
        return command

    def slot_errors(self):
        out = {}
        for r in self.robots:
            shift, yaw = self.slot_error(r)
            out[r.ns] = {'position_m': round(float(np.linalg.norm(shift)), 4),
                         'yaw_deg': round(math.degrees(yaw), 2)}
        return out

    def stage(self):
        info = self.info['staging'] = {}
        self.wait_for(lambda: len(self.odom) == 2, 60.0, 'odometry')
        panel0 = self.panel.copy()
        moved = [0.0]

        def watch():
            moved[0] = max(moved[0], float(np.abs(self.panel - panel0)[:3, 3].max()),
                           float(np.linalg.norm(self.panel[:3, 3] - panel0[:3, 3])))
        watcher = self.create_timer(0.02, watch)
        self.begin('stage_arm')
        for r in self.robots:
            self.joint_pubs[r.ns].publish(JointTrajectoryPoint(
                positions=[float(q) for q in Q_CARRY], time_from_start=duration(ARM_MOVE_S)))
        self.sleep(ARM_MOVE_S)
        self.wait_for(lambda: all(np.abs(np.array(r.state[JOINT_CTRL].q) - Q_CARRY).max() < 0.03
                                  for r in self.robots), 10.0, 'carry pose')
        self.sleep(1.0)
        self.begin('stage_drive')
        self.move_bases({r.ns: self.straight(r, self.args.drive_distance) for r in self.robots}, 20.0)
        self.sleep(1.0)
        info['error_after_drive'] = self.slot_errors()
        self.begin('stage_correct')
        need = [r for r in self.robots
                if np.linalg.norm(self.slot_error(r)[0]) > CORRECTION_LIMITS[0]
                or abs(self.slot_error(r)[1]) > CORRECTION_LIMITS[1]]
        info['corrected'] = [r.ns for r in need]
        if need:
            self.move_bases({r.ns: self.correction(r) for r in need}, 20.0)
            self.sleep(1.0)
        info['error_final'] = self.slot_errors()
        info['panel_shift_mm'] = round(1000 * moved[0], 3)
        self.destroy_timer(watcher)
        self.log(f'staging: {json.dumps(info)}')

    def run(self):
        self.wait_ready()
        start_wall, start_sim = time.time(), self.now()
        try:
            self.stage()
            if self.args.until != 'staging':
                self.grasp()
                self.lift()
            self.info['result'] = 'completed'
        except Broken as e:
            self.info['result'] = 'failed: panel broken'
            self.info['break'] = self.break_info
            self.get_logger().error(f'run failed, panel broken: {e}')
            self.abort_on_break = False
            self.stop_all()
        finally:
            self.info['rtf'] = round((self.now() - start_sim) / (time.time() - start_wall), 3)
        self.recording = False
        self.begin('done')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', default='/tmp/station_carry')
    parser.add_argument('--carry-gains', default=None)
    parser.add_argument('--until', default='end', choices=['staging', 'lift', 'end'])
    parser.add_argument('--drive-distance', type=float, default=PRE_SLOT,
                        help='straight drive from the pre-slot [m]')
    args, ros_args = parser.parse_known_args()
    if args.carry_gains is None:
        args.carry_gains = os.path.join(
            get_package_share_directory('duopal_bringup'), 'config', 'carry_gains.yaml')
    rclpy.init(args=ros_args)
    node = StationCarry(args)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    try:
        node.run()
    finally:
        summary = node.summarize()
        node.save(summary)
        print(json.dumps({k: v for k, v in summary.items() if k != 'phases'}, indent=1))
        executor.shutdown()
        spinner.join(timeout=5.0)
        node.destroy_node()
        rclpy.try_shutdown()
