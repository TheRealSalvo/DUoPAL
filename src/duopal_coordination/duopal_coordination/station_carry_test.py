"""Carries the panel from station A to station B and places it on stand B.

Staging into the station-A slots, grasp and lift, a straight sideways leg away from stand A, Nav2 of
the formation robot to the start of the leg into stand B, that leg closed on the panel pose relative
to the stand, set down, release and retreat.

Each robot takes the panel pose from its own panel detector and the station poses from the markers
seen by its own camera; ground truth only evaluates. With --use-ground-truth it replaces both.
"""
import argparse
import json
import math
import os
import signal
import subprocess
import threading
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Empty
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint
from controller_manager_msgs.srv import SwitchController
from duopal_interfaces.msg import TrafficFlags
from duopal_interfaces.srv import Detect

from duopal_coordination.dual_carry_test import Q_CARRY, Broken, DualCarry
from duopal_coordination.geometry import pose_matrix, roll_pitch_yaw, transform, wrap
from duopal_coordination.single_grasp_test import (CART_CTRL, FINGER_LENGTH, FINGER_OPEN,
                                                   GRASP_DEPTH, JOINT_CTRL, PREGRASP_OFFSET,
                                                   duration)
from duopal_coordination.stations import PRE_SLOT, compose, panel_in_slot, slot_pose
from duopal_description.urdf_tools import ARM_TUCK
from duopal_traffic.worlds import world_config

ARM_MOVE_S = 6.0
DRIVE_SPEED = 0.1
CORRECTION_SPEED, CORRECTION_TURN = 0.05, 0.1
CORRECTION_LIMITS = (0.05, math.radians(2.0))
CORRECTION_GOAL = (0.01, math.radians(0.5))
LEG_SPEED, LEG_TURN, LEG_ACCEL, LEG_GAIN = 0.1, 0.05, 0.1, 0.8
LEG_GOAL = (0.01, math.radians(0.5))
LOWER_DISTANCE, LOWER_STEP = 0.10, 0.005
# Share of the carried vertical load below which the panel rests on the stand.
RESTING_LOAD = 0.3
RETREAT = 0.3
# Age of the newest station-B detection accepted at the end of the leg [simulated s].
STATION_AGE = 5.0


def clip(value, limit):
    return max(-limit, min(limit, value))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def planar(pose):
    return (pose.position.x, pose.position.y, yaw_of(pose.orientation))


def pose_error(found, true, symmetric=False):
    """Position and heading error of two (x, y, yaw); symmetric: heading modulo 180 deg."""
    yaw = wrap(found[2] - true[2])
    if symmetric and abs(yaw) > math.pi / 2:
        yaw = wrap(yaw + math.pi)
    return {'position_cm': round(100 * math.hypot(found[0] - true[0], found[1] - true[1]), 2),
            'yaw_deg': round(math.degrees(yaw), 2)}


class StationCarry(DualCarry):
    def __init__(self, args):
        super().__init__(args)
        self.config = world_config(args.world)
        self.odom = {}
        # Perception of each robot, in its own odom frame.
        self.perceived = not args.use_ground_truth
        self.seen_panel = {}
        self.seen_station = {}
        self.offset = None
        self.detectors = {}
        self.joint_pubs = {}
        for robot in self.robots:
            ns = robot.ns
            self.create_subscription(
                Odometry, f'/{ns}/mobile_base_controller/odometry',
                lambda m, ns=ns: self.odom.__setitem__(ns, m.pose.pose), 1)
            self.detectors[ns] = {
                what: self.create_client(Detect, f'/{ns}/{node}/detect') for what, node in
                (('panel', 'panel_detector'), ('station', 'station_marker_detector'))}
            self.create_subscription(PoseStamped, f'/{ns}/perception/station',
                                     lambda m, ns=ns: self.on_station(ns, m), 1)
            self.joint_pubs[ns] = self.create_publisher(
                JointTrajectoryPoint, f'/{ns}/{JOINT_CTRL}/joint_goal', 10)
        self.traffic = {r.ns: self.create_client(SetParameters,
                                                 f'/{r.ns}/traffic_rules/set_parameters')
                        for r in self.robots}
        self.formation_stack = None
        self.goal_handle = None
        self.fix_cli = self.create_client(Trigger, '/formation_pose/fix')
        self.active_cli = self.create_client(Trigger,
                                             '/formation/lifecycle_manager_formation/is_active')
        self.plan_cli = ActionClient(self, ComputePathToPose, '/formation/compute_path_to_pose')
        self.nav_cli = ActionClient(self, NavigateToPose, '/formation/navigate_to_pose')
        self.formation_pub = self.create_publisher(Twist, '/formation/cmd_vel', 10)
        self.formation_plans = []
        self.create_subscription(Path, '/formation/plan', self.on_formation_plan, 10)
        # During the carry the robots' own navigation and traffic rules must stay silent.
        self.silence = {r.ns: {'cmd_vel_nav': 0, 'traffic_flags': 0} for r in self.robots}
        self.carrying = False
        for r in self.robots:
            self.create_subscription(Twist, f'/{r.ns}/cmd_vel_nav',
                                     lambda m, ns=r.ns: self.count(ns, 'cmd_vel_nav'), 10)
            self.create_subscription(TrafficFlags, f'/{r.ns}/traffic/flags',
                                     lambda m, ns=r.ns: self.on_flags(ns, m), 10)

    def count(self, ns, key):
        if self.carrying:
            self.silence[ns][key] += 1

    def on_flags(self, ns, flags):
        if (flags.estop or flags.yield_right or flags.head_on or flags.corridor_occupied
                or flags.slot_conflict or flags.speed_scale < 0.999):
            self.count(ns, 'traffic_flags')

    def on_formation_plan(self, msg):
        self.formation_plans.append(
            [round(self.now(), 2), [[round(p.pose.position.x, 3), round(p.pose.position.y, 3)]
                                    for p in msg.poses]])

    # Perception

    def on_station(self, ns, msg):
        self.seen_station[ns] = (planar(msg.pose), self.now())

    def odom_matrix(self, ns):
        return pose_matrix(self.odom[ns])

    def detect(self, what, station, robots, track=False, required=True):
        """Calls the detectors of the robots together; results by robot, with their true error."""
        request = Detect.Request(station=station, track=track)
        futures = {}
        for r in robots:
            client = self.detectors[r.ns][what]
            if not client.wait_for_service(timeout_sec=30.0):
                raise RuntimeError(f'{r.ns}: no {what} detector')
            futures[r.ns] = client.call_async(request)
        self.wait_for(lambda: all(f.done() for f in futures.values()), 300.0, f'{what} detection')
        out = {}
        for r in robots:
            res = futures[r.ns].result()
            entry = out[r.ns] = {'found': res.success, 'message': res.message,
                                 'frames': res.frames, 'time_s': round(res.duration, 2),
                                 'quality': round(res.quality, 4)}
            if not res.success:
                if required:
                    raise RuntimeError(f'{r.ns}: {res.message}')
                continue
            if what == 'panel':
                self.seen_panel[r.ns] = pose_matrix(res.pose.pose)
            else:
                self.seen_station[r.ns] = (planar(res.pose.pose), self.now())
            if station:
                entry['error'] = self.perception_error(what, station, r)
        self.log(f'{what} {station}: {json.dumps(out)}')
        return out

    def in_world(self, robot, m):
        """A pose of the robot's odom frame in the world, for the evaluation."""
        return robot.base @ np.linalg.inv(self.odom_matrix(robot.ns)) @ m

    def perception_error(self, what, station, robot):
        if what == 'panel':
            m = self.in_world(robot, self.seen_panel[robot.ns])
            true = (self.panel[0, 3], self.panel[1, 3], roll_pitch_yaw(self.panel)[2])
            out = pose_error((m[0, 3], m[1, 3], roll_pitch_yaw(m)[2]), true, symmetric=True)
            out['height_cm'] = round(100 * float(m[2, 3] - self.panel[2, 3]), 2)
            return out
        (x, y, yaw), _ = self.seen_station[robot.ns]
        m = self.in_world(robot, transform((x, y, 0.0), (0, 0, math.sin(yaw / 2), math.cos(yaw / 2))))
        true = self.config['stations'][station]
        out = pose_error((m[0, 3], m[1, 3], roll_pitch_yaw(m)[2]), true)
        # Effect of both errors at the robot's slot, where the pose is used.
        out['at_slot_cm'] = pose_error(compose((m[0, 3], m[1, 3], roll_pitch_yaw(m)[2]),
                                               self.config['slots'][robot.ns]),
                                       slot_pose(self.config, station, robot.ns))['position_cm']
        return out

    def perceived_panel(self, robot):
        """Panel in the robot's base frame from its own detection and odometry."""
        return np.linalg.inv(self.odom_matrix(robot.ns)) @ self.seen_panel[robot.ns]

    def panel_in_torso(self, robot):
        if self.perceived:
            return np.linalg.inv(robot.base_to_torso) @ self.perceived_panel(robot)
        return np.linalg.inv(robot.base @ robot.base_to_torso) @ self.panel

    def panel_heights(self):
        if self.perceived:
            return [float(self.seen_panel[r.ns][2, 3]) for r in self.robots]
        return super().panel_heights()

    def check_grasp(self):
        """True position of each gripper against the edge it should hold."""
        out = self.info['grasp_error'] = {}
        for r in self.robots:
            tip = r.base @ self.lookup(f'{r.ns}/base_footprint', f'{r.ns}/gripper_grasping_frame')
            local = np.linalg.inv(self.panel) @ tip
            out[r.ns] = {'lateral_cm': round(100 * float(local[1, 3]), 2),
                         'height_cm': round(100 * float(local[2, 3]), 2),
                         'outside_end_cm': round(100 * float(abs(local[0, 3]) - 0.5), 2),
                         'nominal_outside_end_cm': round(100 * (FINGER_LENGTH - GRASP_DEPTH), 2)}
        self.log(f'grasp: {out}')

    def leader_offset(self):
        """Panel centre in the leader's base frame (x, y, yaw), from its detection."""
        m = self.perceived_panel(self.robots[0])
        yaw = roll_pitch_yaw(m)[2]
        if abs(yaw) > math.pi / 2:
            yaw = wrap(yaw + math.pi)
        return (float(m[0, 3]), float(m[1, 3]), yaw)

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
        """Translation (base frame) and rotation that would put the robot in its slot.

        Slot of the station seen by the robot's marker detector; with ground truth, slot of the
        true panel.
        """
        if self.perceived:
            station = self.seen_station[robot.ns][0]
            slot = compose(station, self.config['slots'][robot.ns])
            dx, dy, yaw = self.error_to(planar(self.odom[robot.ns]), slot)
            return np.array([dx, dy]), yaw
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
        """Errors the robots see, and the true ones against the station slot."""
        out = {}
        for r in self.robots:
            shift, yaw = self.slot_error(r)
            true = slot_pose(self.config, 'a', r.ns)
            base = (r.base[0, 3], r.base[1, 3], roll_pitch_yaw(r.base)[2])
            out[r.ns] = {'position_m': round(float(np.linalg.norm(shift)), 4),
                         'yaw_deg': round(math.degrees(yaw), 2), 'true': pose_error(base, true)}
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
        if self.perceived:
            self.begin('detect_at_pre_slot')
            info['panel_detection'] = self.detect('panel', 'a', self.robots)
            info['station_at_pre_slot'] = self.detect('station', 'a', self.robots)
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
        if self.perceived:
            # A marker hidden at the slot leaves the pose from the pre-slot, held by odometry.
            info['station_at_slot'] = self.detect('station', 'a', self.robots, required=False)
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
        if self.perceived:
            self.offset = self.leader_offset()
        self.log(f'staging: {json.dumps(info)}')

    def set_mode(self, mode):
        for ns, client in self.traffic.items():
            request = SetParameters.Request(parameters=[Parameter(name='mode', value=ParameterValue(
                type=ParameterType.PARAMETER_STRING, string_value=mode))])
            if not self.call(client, request).results[0].successful:
                raise RuntimeError(f'{ns}: traffic mode {mode} rejected')

    def start_formation(self):
        self.begin('start_formation')
        self.set_mode('carrying')
        os.makedirs(self.args.out, exist_ok=True)
        with open(os.path.join(self.args.out, 'formation.log'), 'w') as log:
            self.formation_stack = subprocess.Popen(
                ['ros2', 'launch', 'duopal_bringup', 'formation_nav.launch.py',
                 f'use_ground_truth:={str(not self.perceived).lower()}'],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        # The costmaps need the formation frame before they can activate.
        self.wait_for(lambda: self.trigger(self.fix_cli, 'formation offset').success, 60.0,
                      'formation offset')
        self.wait_for(self.formation_active, 300.0, 'formation stack')
        # Costmaps fill with the first scans.
        self.sleep(3.0)

    def formation_active(self):
        try:
            return self.call(self.active_cli, Trigger.Request(), timeout=5.0).success
        except RuntimeError:
            return False

    def stop_formation(self):
        if self.formation_stack is not None:
            os.killpg(self.formation_stack.pid, signal.SIGINT)
            try:
                self.formation_stack.wait(20.0)
            except subprocess.TimeoutExpired:
                os.killpg(self.formation_stack.pid, signal.SIGKILL)
            self.formation_stack = None

    def goal_pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return pose

    def wait_future(self, future, timeout, what):
        self.wait_for(future.done, timeout, what)
        return future.result()

    def plan(self, goal, start=None):
        """Path of the formation planner as an array of points; empty if there is none."""
        if not self.plan_cli.wait_for_server(timeout_sec=30.0):
            raise RuntimeError('no formation planner')
        request = ComputePathToPose.Goal(goal=self.goal_pose(*goal), planner_id='GridBased')
        if start is not None:
            request.start, request.use_start = self.goal_pose(*start), True
        handle = self.wait_future(self.plan_cli.send_goal_async(request), 30.0, 'plan goal')
        result = self.wait_future(handle.get_result_async(), 30.0, 'plan')
        return np.array([[p.pose.position.x, p.pose.position.y]
                         for p in result.result.path.poses]).reshape(-1, 2)

    def path_report(self, path):
        if len(path) < 2:
            return {'found': False}
        crossed = []
        for gap in self.config['gaps']:
            for a, b in zip(path[:-1], path[1:]):
                if (a[0] - gap['x']) * (b[0] - gap['x']) <= 0 and abs(a[1] - gap['y']) < 1.0:
                    crossed.append(gap['y'])
                    break
        return {'found': True, 'length_m': round(float(np.linalg.norm(
                    np.diff(path, axis=0), axis=1).sum()), 2),
                'start': path[0].round(2).tolist(), 'end': path[-1].round(2).tolist(),
                'gaps_crossed': crossed, 'max_y': round(float(path[:, 1].max()), 2)}

    def plan_only(self):
        self.start_formation()
        a, b = (compose(self.config['stations'][n], self.config['station_leg']) for n in 'ab')
        self.info['plans'] = {'leg_a_to_leg_b': self.path_report(self.plan(b, start=a))}
        self.info['paths'] = {'leg_a_to_leg_b': self.plan(b, start=a).round(3).tolist()}

    # Station legs: straight moves of the formation

    def formation_leg(self, name, error, timeout):
        """Drives the formation until error() = (dx, dy, dyaw) in its own frame vanishes."""
        self.begin(name)
        command = np.zeros(3)
        end, last = self.now() + timeout, self.now()
        wall = time.time() + 20.0 * timeout + 30.0
        settled = None
        while True:
            self.check_break()
            now = self.now()
            if now > end or time.time() > wall:
                raise RuntimeError(f'{name} timed out, error {error()}')
            dx, dy, dyaw = error()
            distance = math.hypot(dx, dy)
            done = distance < LEG_GOAL[0] and abs(dyaw) < LEG_GOAL[1]
            wanted = np.zeros(3)
            if not done:
                k = min(LEG_GAIN, LEG_SPEED / max(distance, 1e-6))
                wanted = np.array([k * dx, k * dy, clip(LEG_GAIN * dyaw, LEG_TURN)])
                settled = None
            elif settled is None:
                settled = now
            elif now - settled > 2.0:
                break
            step = LEG_ACCEL * max(now - last, 0.0)
            last = now
            command += np.clip(wanted - command, -step, step)
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = map(float, command)
            self.formation_pub.publish(msg)
            time.sleep(0.02)
        self.formation_pub.publish(Twist())
        self.sleep(2.0)

    def error_to(self, pose, target):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        dx, dy = target[0] - pose[0], target[1] - pose[1]
        return c * dx + s * dy, -s * dx + c * dy, wrap(target[2] - pose[2])

    def formation_tf(self):
        m = self.lookup('map', 'formation/base_link')
        return float(m[0, 3]), float(m[1, 3]), roll_pitch_yaw(m)[2]

    def panel_planar(self):
        yaw = roll_pitch_yaw(self.panel)[2]
        wanted = self.config['stations']['a'][2]
        if abs(wrap(yaw - wanted)) > math.pi / 2:
            yaw = wrap(yaw + math.pi)
        return float(self.panel[0, 3]), float(self.panel[1, 3]), yaw

    def placement_error(self):
        x, y, yaw = self.panel_planar()
        bx, by, byaw = self.config['stations']['b']
        return {'position_m': round(math.hypot(x - bx, y - by), 4),
                'dx_m': round(x - bx, 4), 'dy_m': round(y - by, 4),
                'yaw_deg': round(math.degrees(wrap(yaw - byaw)), 2)}

    def depart(self):
        start = self.formation_tf()
        target = compose(start, self.config['station_leg'])
        self.formation_leg('leg_from_a', lambda: self.error_to(self.formation_tf(), target), 60.0)

    def navigate(self):
        self.begin('navigate')
        goal = compose(self.config['stations']['b'], self.config['station_leg'])
        if not self.nav_cli.wait_for_server(timeout_sec=30.0):
            raise RuntimeError('no formation navigator')
        handle = self.wait_future(self.nav_cli.send_goal_async(
            NavigateToPose.Goal(pose=self.goal_pose(*goal))), 30.0, 'navigation goal')
        if not handle.accepted:
            raise RuntimeError('navigation goal rejected')
        result = handle.get_result_async()
        self.goal_handle = handle
        self.wait_for(result.done, 3000.0, 'navigation result')
        self.goal_handle = None
        if result.result().status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'navigation failed, status {result.result().status}')
        self.info['panel_after_navigation'] = [round(v, 4) for v in self.panel_planar()]

    def map_station(self, robot, station):
        """Station pose in the robot's odom frame from the map and its localization."""
        m = (self.odom_matrix(robot.ns) @ np.linalg.inv(self.lookup('map', f'{robot.ns}/base_footprint')))
        x, y, yaw = self.config['stations'][station]
        return compose((m[0, 3], m[1, 3], roll_pitch_yaw(m)[2]), (x, y, yaw))

    def final_alignment(self):
        """Panel (leader base + grasp offset) over stand B as seen by the leader's markers."""
        leader = self.robots[0]
        info = self.info['alignment'] = {}
        self.seen_station.pop(leader.ns, None)
        info['at_start'] = self.detect('station', 'b', [leader], track=True,
                                       required=False)[leader.ns]
        fallback = None if leader.ns in self.seen_station else self.map_station(leader, 'b')

        samples = info['samples'] = []

        def error():
            seen = self.seen_station.get(leader.ns)
            if seen is not None and (not samples or self.now() - samples[-1]['t'] > 2.0):
                e = self.perception_error('station', 'b', leader)
                e['range_m'] = round(math.dist(planar(self.odom[leader.ns])[:2], seen[0][:2]), 2)
                samples.append(dict(e, t=round(self.now(), 1)))
            if seen is not None and 'first_seen_range_m' not in info:
                panel = compose(planar(self.odom[leader.ns]), self.offset)
                info['first_seen_range_m'] = round(math.hypot(panel[0] - seen[0][0],
                                                              panel[1] - seen[0][1]), 2)
            return self.error_to(compose(planar(self.odom[leader.ns]), self.offset),
                                 seen[0] if seen is not None else fallback)
        self.formation_leg('leg_into_b', error, 90.0)
        seen = self.seen_station.get(leader.ns)
        if seen is None or self.now() - seen[1] > STATION_AGE:
            raise RuntimeError('station B marker not seen at the end of the leg')
        info['at_end'] = {'age_s': round(self.now() - seen[1], 2),
                          'error': self.perception_error('station', 'b', leader)}
        info['tracking'] = self.detect('station', '', [leader], required=False)[leader.ns]['message']

    def arrive(self):
        if self.perceived:
            self.final_alignment()
        else:
            target = tuple(self.config['stations']['b'])
            self.formation_leg('leg_into_b',
                               lambda: self.error_to(self.panel_planar(), target), 90.0)
        self.info['arrival_error'] = self.placement_error()
        self.log(f'arrival: {self.info["arrival_error"]}')

    # Set down and leave

    def vertical_load(self, robot):
        rotation = self.lookup(f'{robot.ns}/base_footprint', f'{robot.ns}/wrist_ft_link')[:3, :3]
        return float(-(rotation @ robot.wrench[:3])[2])

    def lower(self):
        self.begin('restore_gains')
        self.set_gains(self.normal_gains)
        self.sleep(2.0)
        self.begin('lower')
        carried = [self.vertical_load(r) for r in self.robots]
        refs = [r.ref() for r in self.robots]
        quats = [r.quat for r in self.robots]
        travel, resting = 0.0, False
        while travel < LOWER_DISTANCE - 1e-6 and not resting:
            travel += LOWER_STEP
            down = np.array([0.0, 0.0, travel])
            for robot, ref, quat in zip(self.robots, refs, quats):
                self.cart_goal(robot, ref - down, quat, 0.25)
            self.sleep(0.4)
            loads = [self.vertical_load(r) for r in self.robots]
            resting = all(now < RESTING_LOAD * before for now, before in zip(loads, carried))
        self.info['set_down'] = {
            'travel_m': round(travel, 3), 'load_dropped': resting,
            'load_carried_N': [round(v, 2) for v in carried],
            'load_after_N': [round(self.vertical_load(r), 2) for r in self.robots],
            'panel_z': round(float(self.panel[2, 3]), 4)}
        self.log(f'set down: {self.info["set_down"]}')
        self.lowered = [ref - np.array([0.0, 0.0, travel]) for ref in refs]
        self.sleep(1.0)

    def release(self):
        for r in self.robots:
            self.trigger(r.clear, f'{r.ns} payload clear')
        self.begin('release')
        self.trigger(self.disarm_cli, 'monitor')
        for r in self.robots:
            r.panel_state = None
            r.detach_pub.publish(Empty())
        self.wait_for(lambda: all(r.panel_state == 'detached' for r in self.robots), 10.0, 'detach')
        self.gripper(FINGER_OPEN, 1.5)
        self.sleep(2.5)
        self.info['placement_error'] = self.placement_error()
        released = self.panel.copy()
        self.begin('retreat')
        quats = [r.quat for r in self.robots]
        self.move([p - (PREGRASP_OFFSET + GRASP_DEPTH) * r.axis
                   for p, r in zip(self.lowered, self.robots)], quats, 3.0, settle=1.0, tol=0.05)
        self.move_bases({r.ns: self.straight(r, -RETREAT) for r in self.robots}, 20.0)
        self.sleep(1.0)
        self.begin('tuck')
        self.recording = False
        for r in self.robots:
            request = SwitchController.Request(
                deactivate_controllers=[CART_CTRL], activate_controllers=[JOINT_CTRL],
                strictness=SwitchController.Request.STRICT)
            if not self.call(r.switch, request).ok:
                raise RuntimeError('controller switch failed')
            r.state.pop(JOINT_CTRL, None)
        self.wait_for(lambda: all(JOINT_CTRL in r.state for r in self.robots), 10.0, 'joint state')
        for r in self.robots:
            self.joint_pubs[r.ns].publish(JointTrajectoryPoint(
                positions=[float(q) for q in ARM_TUCK], time_from_start=duration(ARM_MOVE_S)))
        self.sleep(ARM_MOVE_S + 1.0)
        self.info['tuck_error_deg'] = round(float(max(np.degrees(np.abs(
            np.array(r.state[JOINT_CTRL].q) - ARM_TUCK)).max() for r in self.robots)), 2)
        self.info['panel_shift_after_release_mm'] = round(
            1000 * float(np.linalg.norm(self.panel[:3, 3] - released[:3, 3])), 2)
        self.info['panel_final'] = self.panel[:3, 3].round(4).tolist()

    def carry(self):
        self.carrying = True
        self.begin('enable_admittance')
        self.enable_admittance(True)
        self.sleep(1.0)
        self.depart()
        self.navigate()
        self.arrive()
        self.enable_admittance(False)
        self.sleep(1.0)
        self.carrying = False
        self.info['own_stacks_during_carry'] = self.silence

    def run(self):
        self.wait_ready()
        start_wall, start_sim = time.time(), self.now()
        try:
            self.stage()
            if self.args.until == 'plan':
                self.plan_only()
            elif self.args.until != 'staging':
                self.grasp()
                self.lift()
                if self.args.until == 'end':
                    self.start_formation()
                    self.carry()
                    self.lower()
                    self.release()
            self.info['result'] = 'completed'
        except Broken as e:
            self.info['result'] = 'failed: panel broken'
            self.info['break'] = self.break_info
            self.get_logger().error(f'run failed, panel broken: {e}')
            self.fail()
        except RuntimeError as e:
            self.info['result'] = f'failed: {e}'
            self.get_logger().error(f'run failed: {e}')
            self.fail()
        finally:
            self.stop_formation()
            self.info['total_sim_s'] = round(self.now() - start_sim, 1)
            self.info['total_wall_s'] = round(time.time() - start_wall, 1)
            self.info['rtf'] = round((self.now() - start_sim) / (time.time() - start_wall), 3)
        self.recording = False
        self.begin('done')

    def fail(self):
        self.abort_on_break = False
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.formation_pub.publish(Twist())
        self.stop_all()

    def save(self, summary):
        super().save(summary)
        with open(os.path.join(self.args.out, 'formation_plans.json'), 'w') as f:
            json.dump(self.formation_plans, f)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', default='/tmp/station_carry')
    parser.add_argument('--carry-gains', default=None)
    parser.add_argument('--until', default='end', choices=['staging', 'plan', 'lift', 'end'])
    parser.add_argument('--drive-distance', type=float, default=PRE_SLOT,
                        help='straight drive from the pre-slot [m]')
    parser.add_argument('--world', default='duopal_room.sdf', help='world of the launch')
    parser.add_argument('--use-ground-truth', nargs='?', const='true', default='false',
                        help='true panel and station poses instead of perception')
    args, ros_args = parser.parse_known_args()
    args.record_period = 0.05
    args.use_ground_truth = args.use_ground_truth.lower() == 'true'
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
        print(json.dumps({k: v for k, v in summary.items() if k not in ('phases', 'paths')},
                         indent=1))
        executor.shutdown()
        spinner.join(timeout=5.0)
        node.destroy_node()
        rclpy.try_shutdown()
