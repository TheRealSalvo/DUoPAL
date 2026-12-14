"""/mission/grasp, /mission/transport and /mission/place: the steps that move both robots together.

Grasp: synchronized grasp at the slots from each robot's own panel detection, lift, carry gains and
payload estimate. Transport: straight leg out of the station, Nav2 of the formation robot, leg into
the target stand closed on the leader's station marker. Place: lower, release, back off and tuck.
"""
import argparse
import math
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import SwitchController
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Empty
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

from duopal_coordination.dual_carry_test import Q_CARRY, ROBOTS, DualCarry
from duopal_coordination.geometry import pose_matrix, roll_pitch_yaw, wrap
from duopal_coordination.single_grasp_test import (CART_CTRL, FINGER_LENGTH, FINGER_OPEN,
                                                   GRASP_DEPTH, JOINT_CTRL, PREGRASP_OFFSET,
                                                   duration)
from duopal_coordination.stations import compose
from duopal_coordination.waits import Deadline
from duopal_description.urdf_tools import ARM_TUCK
from duopal_interfaces.action import Grasp, Place, Transport
from duopal_interfaces.msg import TrafficFlags
from duopal_mission.common import (Mission, clip, error_to, goal_pose, planar, pose_error, spin)
from duopal_traffic.worlds import world_config

ARM_MOVE_S = 6.0
LEG_SPEED, LEG_TURN, LEG_ACCEL, LEG_GAIN = 0.1, 0.05, 0.1, 0.8
LEG_GOAL = (0.01, math.radians(0.5))
LOWER_DISTANCE, LOWER_STEP = 0.10, 0.005
# Share of the carried vertical load below which the panel rests on the stand.
RESTING_LOAD = 0.3
RETREAT = 0.3
# Age of the newest station detection accepted at the end of the leg [simulated s].
STATION_AGE = 5.0


class TaskServer(DualCarry, Mission):
    def __init__(self, args):
        super().__init__(args, name='task_server')
        self.config = world_config(self.declare_parameter('world', 'duopal_room.sdf').value)
        self.perceived = not self.declare_parameter('use_ground_truth', False).value
        self.offset = None
        self.normal_gains = None
        self.station_error = None
        self.phase_feedback = None
        self.target = None
        self.lowered = None
        self.history = []
        self.init_mission()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.joint_pubs = {}
        for robot in self.robots:
            ns = robot.ns
            self.create_subscription(
                PoseStamped, f'/{ns}/perception/panel',
                lambda m, ns=ns: self.seen_panel.__setitem__(ns, pose_matrix(m.pose)), latched)
            self.joint_pubs[ns] = self.create_publisher(
                JointTrajectoryPoint, f'/{ns}/{JOINT_CTRL}/joint_goal', 10)
        self.create_subscription(PoseStamped, '/formation/offset',
                                 lambda m: setattr(self, 'offset', planar(m.pose)), 1)
        self.fix_cli = self.create_client(Trigger, '/formation_pose/fix')
        self.nav_cli = ActionClient(self, NavigateToPose, '/formation/navigate_to_pose')
        self.formation_pub = self.create_publisher(Twist, '/formation/cmd_vel', 10)
        self.nav_handle = None
        # During the carry the robots' own navigation and traffic rules must stay silent.
        self.carrying = False
        self.silence = {}
        for r in self.robots:
            self.create_subscription(Twist, f'/{r.ns}/cmd_vel_nav',
                                     lambda m, ns=r.ns: self.count(ns, 'cmd_vel_nav'), 10)
            self.create_subscription(TrafficFlags, f'/{r.ns}/traffic/flags',
                                     lambda m, ns=r.ns: self.on_flags(ns, m), 10)
        self.create_timer(0.5, self.publish_feedback)
        self.serve(Grasp, '/mission/grasp', self.execute_grasp)
        self.serve(Transport, '/mission/transport', self.execute_transport)
        self.serve(Place, '/mission/place', self.execute_place)

    # Common

    def check_break(self):
        self.check_cancel()
        super().check_break()

    def record(self):
        """Metrics are recorded outside the servers."""

    def set_reference(self):
        """Ground-truth formation reference, used by the carry test only."""

    def safe_stop(self):
        self.carrying = False
        self.phase_feedback = None
        if self.nav_handle is not None:
            self.nav_handle.cancel_goal_async()
            self.nav_handle = None
        self.formation_pub.publish(Twist())
        self.stop_all()
        for r in self.robots:
            self.publish_velocity(r, (0.0, 0.0, 0.0))

    def ready(self):
        self.wait_for(lambda: len(self.odom) == 2 and all(r.limits is not None
                      for r in self.robots), 120.0, 'controller states and odometry')
        for r in self.robots:
            r.base_to_torso = self.lookup(f'{r.ns}/base_footprint', f'{r.ns}/torso_lift_link')

    def holding(self):
        return any(r.panel_state == 'attached' for r in self.robots)

    def require_panel_held(self):
        if not all(r.panel_state == 'attached' for r in self.robots):
            raise RuntimeError('the panel is not held by both robots')

    def publish_feedback(self):
        if self.goal is None or self.phase_feedback is None:
            return
        action, values = self.phase_feedback, {'phase': self.phase}
        if action is Transport:
            monitor = self.monitor
            values.update(f_int=float(monitor.f_int) if monitor else 0.0,
                          tilt_deg=math.degrees(monitor.tilt) if monitor else 0.0)
            if self.target is not None:
                here = self.formation_tf()
                values['distance_remaining'] = math.dist(here[:2], self.target[:2])
            self.history.append({
                't': round(self.now(), 1), 'phase': self.phase,
                'distance_remaining': round(values.get('distance_remaining', 0.0), 2),
                'f_int_N': round(values['f_int'], 3), 'tilt_deg': round(values['tilt_deg'], 3),
                **self.peaks()})
        self.feedback(action, **values)

    def finish_report(self, report):
        # The value that broke the panel can arrive after the step has ended.
        if 'peak_f_int_N' in report:
            report.update(self.peaks())

    def peaks(self):
        """Peaks of the fragility monitor since it was armed at the grasp."""
        if self.monitor is None:
            return {}
        return {'peak_f_int_N': round(self.monitor.peak_f_int, 3),
                'peak_tilt_deg': round(math.degrees(self.monitor.peak_tilt), 3)}

    # Grasp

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
        out = self.info['grasp_error_true'] = {}
        for r in self.robots:
            if r.base is None or self.panel is None:
                continue
            tip = r.base @ self.lookup(f'{r.ns}/base_footprint', f'{r.ns}/gripper_grasping_frame')
            local = np.linalg.inv(self.panel) @ tip
            out[r.ns] = {'lateral_cm': round(100 * float(local[1, 3]), 2),
                         'height_cm': round(100 * float(local[2, 3]), 2),
                         'outside_end_cm': round(100 * float(abs(local[0, 3]) - 0.5), 2),
                         'nominal_outside_end_cm': round(100 * (FINGER_LENGTH - GRASP_DEPTH), 2)}
        self.log(f'grasp: {out}')

    def active_controllers(self):
        for r in self.robots:
            r.state.clear()
        self.wait_for(lambda: all(r.state for r in self.robots), 10.0, 'arm controller state')
        return [CART_CTRL if CART_CTRL in r.state else JOINT_CTRL for r in self.robots]

    def recover_arms(self):
        """After a failed attempt: open, back off along the approach and return to carry pose #2."""
        active = self.active_controllers()
        if all(c == JOINT_CTRL for c in active):
            return
        self.begin('recover_arms')
        self.gripper(FINGER_OPEN, 1.5)
        self.sleep(2.0)
        for robot, controller in zip(self.robots, active):
            if controller != CART_CTRL:
                continue
            q = robot.state[CART_CTRL].ee_pose_ref.orientation
            back = robot.ref() - np.array([PREGRASP_OFFSET + GRASP_DEPTH, 0.0, 0.0])
            self.cart_goal(robot, back, [q.x, q.y, q.z, q.w], 3.0)
        self.sleep(4.0)
        for robot, controller in zip(self.robots, active):
            if controller == CART_CTRL:
                self.switch_to(robot, JOINT_CTRL, CART_CTRL)
        self.joints(Q_CARRY)

    def switch_to(self, robot, activate, deactivate):
        request = SwitchController.Request(
            deactivate_controllers=[deactivate], activate_controllers=[activate],
            strictness=SwitchController.Request.STRICT)
        if not self.call(robot.switch, request).ok:
            raise RuntimeError(f'{robot.ns}: controller switch failed')

    def joints(self, q):
        """Both arms to the joint pose with the joint controller."""
        for r in self.robots:
            r.state.pop(JOINT_CTRL, None)
        self.wait_for(lambda: all(JOINT_CTRL in r.state for r in self.robots), 10.0, 'joint state')
        for r in self.robots:
            self.joint_pubs[r.ns].publish(JointTrajectoryPoint(
                positions=[float(v) for v in q], time_from_start=duration(ARM_MOVE_S)))
        self.sleep(ARM_MOVE_S + 1.0)

    def execute_grasp(self, request, result, report):
        self.phase_feedback = Grasp
        self.info = {'payload': {}, 'events': []}
        self.phase_log = []
        self.break_info = None
        try:
            self.ready()
            if self.holding():
                raise RuntimeError('the panel is already held')
            if self.perceived:
                self.wait_for(lambda: len(self.seen_panel) == 2, 30.0, 'panel detections')
            else:
                self.wait_for(lambda: self.panel is not None and all(
                    r.base is not None for r in self.robots), 30.0, 'ground truth')
            self.recover_arms()
            self.grasp()
            self.begin('formation_offset')
            response = self.trigger(self.fix_cli, 'formation offset')
            if not response.success:
                raise RuntimeError(f'formation offset: {response.message}')
            self.lift()
        finally:
            result.holding = self.holding()
            report.update(self.info, phase_log=self.phase_log)
        errors = self.info.get('grasp_error_true', {})
        result.grasp_error_cm = [float(errors.get(ns, {}).get('lateral_cm', math.nan))
                                 for ns in ROBOTS]
        estimates = self.info['payload'].get('estimates', {})
        result.payload_mass = [float((estimates.get(ns) or {}).get('mass', math.nan))
                               for ns in ROBOTS]
        result.payload_applied = bool(self.info['payload'].get('applied', False))
        self.phase_feedback = None
        result.message = 'panel held and lifted'

    # Transport

    def formation_tf(self):
        m = self.lookup('map', 'formation/base_link')
        return float(m[0, 3]), float(m[1, 3]), roll_pitch_yaw(m)[2]

    def panel_planar(self, station):
        yaw = roll_pitch_yaw(self.panel)[2]
        if abs(wrap(yaw - self.config['stations'][station][2])) > math.pi / 2:
            yaw = wrap(yaw + math.pi)
        return float(self.panel[0, 3]), float(self.panel[1, 3]), yaw

    def panel_error(self, station):
        """True panel against the stand of the station."""
        if self.panel is None:
            return None
        return pose_error(self.panel_planar(station), self.config['stations'][station])

    def formation_leg(self, name, error, timeout):
        """Drives the formation until error() = (dx, dy, dyaw) in its own frame vanishes."""
        self.begin(name)
        command = np.zeros(3)
        deadline, last = Deadline(self.now, timeout), self.now()
        settled = None
        while True:
            self.check_break()
            now = self.now()
            if deadline.expired():
                raise RuntimeError(f'{name} timed out ({deadline.reason}), error {error()}')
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

    def navigate(self, goal):
        self.begin('navigate')
        self.wait_for(self.nav_cli.server_is_ready, 60.0, 'the formation navigator')
        for _ in range(20):
            handle = self.wait_future(self.nav_cli.send_goal_async(
                NavigateToPose.Goal(pose=goal_pose(*goal))), 30.0, 'navigation goal')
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

    def map_station(self, robot, station):
        """Station pose in the robot's odom frame from the map and its localization."""
        m = self.odom_matrix(robot.ns) @ np.linalg.inv(
            self.lookup('map', f'{robot.ns}/base_footprint'))
        return compose((m[0, 3], m[1, 3], roll_pitch_yaw(m)[2]), self.config['stations'][station])

    def panel_odom(self):
        """Panel centre in the leader's odom frame, from the live formation offset."""
        return compose(planar(self.odom[ROBOTS[0]]), self.offset)

    def station_alignment(self, station):
        """Panel against the stand as the leader sees them."""
        seen = self.seen_station[ROBOTS[0]][0]
        return pose_error(self.panel_odom(), seen, symmetric=True)

    def final_alignment(self, station, info):
        """Panel (leader base + wrist offset) over the stand as seen by the leader's markers."""
        leader = self.robots[0]
        self.seen_station.pop(leader.ns, None)
        info['at_start'] = self.detect('station', station, [leader], track=True,
                                       required=False)[leader.ns]
        fallback = None if leader.ns in self.seen_station else self.map_station(leader, station)
        samples = info['samples'] = []

        def error():
            seen = self.seen_station.get(leader.ns)
            if seen is not None and (not samples or self.now() - samples[-1]['t'] > 2.0):
                e = self.perception_error('station', station, leader) or {}
                e['range_m'] = round(math.dist(planar(self.odom[leader.ns])[:2], seen[0][:2]), 2)
                samples.append(dict(e, t=round(self.now(), 1)))
            if seen is not None and 'first_seen_range_m' not in info:
                info['first_seen_range_m'] = round(math.dist(self.panel_odom()[:2], seen[0][:2]), 2)
            return error_to(self.panel_odom(), seen[0] if seen is not None else fallback)

        self.formation_leg('leg_into_station', error, 90.0)
        seen = self.seen_station.get(leader.ns)
        if seen is None or self.now() - seen[1] > STATION_AGE:
            raise RuntimeError(f'station {station} marker not seen at the end of the leg')
        info['at_end'] = {'age_s': round(self.now() - seen[1], 2),
                          'error_true': self.perception_error('station', station, leader)}
        info['tracking'] = self.detect('station', '', [leader], required=False)[leader.ns]['message']

    def count(self, ns, key):
        if self.carrying:
            self.silence[ns][key] += 1

    def on_flags(self, ns, flags):
        if (flags.estop or flags.yield_right or flags.head_on or flags.corridor_occupied
                or flags.slot_conflict or flags.speed_scale < 0.999):
            self.count(ns, 'traffic_flags')

    def execute_transport(self, request, result, report):
        start, goal = request.from_station, request.to_station
        for station in (start, goal):
            if station not in self.config['stations']:
                raise RuntimeError(f'unknown station {station}')
        self.phase_feedback = Transport
        self.info = {'payload': {}, 'events': []}
        self.phase_log = []
        self.silence = {r.ns: {'cmd_vel_nav': 0, 'traffic_flags': 0} for r in self.robots}
        self.history = []
        try:
            self.ready()
            self.require_panel_held()
            self.wait_for(lambda: self.offset is not None, 30.0, 'formation offset')
            self.target = compose(self.config['stations'][goal], self.config['station_leg'])
            self.carrying = True
            self.begin('enable_admittance')
            self.enable_admittance(True)
            self.sleep(1.0)
            target = compose(self.formation_tf(), self.config['station_leg'])
            self.formation_leg('leg_out', lambda: error_to(self.formation_tf(), target), 60.0)
            self.navigate(self.target)
            report['panel_after_navigation_error_true'] = self.panel_error(goal)
            alignment = report['alignment'] = {}
            if self.perceived:
                self.final_alignment(goal, alignment)
            else:
                stand = tuple(self.config['stations'][goal])
                self.formation_leg('leg_into_station',
                                   lambda: error_to(self.panel_planar(goal), stand), 90.0)
            self.enable_admittance(False)
            self.sleep(1.0)
            self.carrying = False
        finally:
            self.target = None
            report.update(self.peaks(), phase_log=self.phase_log,
                          own_stacks_during_carry=self.silence, feedback=self.history)
        report['arrival_error_true'] = self.panel_error(goal)
        if self.perceived:
            seen = report['alignment_error_perceived'] = self.station_alignment(goal)
        else:
            seen = report['arrival_error_true']
        result.alignment_error_cm = float(seen['position_cm'])
        result.alignment_error_deg = float(seen['yaw_deg'])
        self.phase_feedback = None
        result.message = f'panel over station {goal}'

    # Place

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
            'load_after_N': [round(self.vertical_load(r), 2) for r in self.robots]}
        self.log(f'set down: {self.info["set_down"]}')
        self.lowered = [ref - np.array([0.0, 0.0, travel]) for ref in refs]
        self.sleep(1.0)

    def release(self, station):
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
        self.info['placement_error_true'] = self.panel_error(station)
        released = None if self.panel is None else self.panel.copy()
        self.begin('retreat')
        quats = [r.quat for r in self.robots]
        self.move([p - (PREGRASP_OFFSET + GRASP_DEPTH) * r.axis
                   for p, r in zip(self.lowered, self.robots)], quats, 3.0, settle=1.0, tol=0.05)
        self.move_bases({r.ns: self.straight(r, -RETREAT) for r in self.robots}, 20.0)
        self.sleep(1.0)
        self.begin('tuck')
        for r in self.robots:
            self.switch_to(r, JOINT_CTRL, CART_CTRL)
        self.joints(ARM_TUCK)
        self.info['tuck_error_deg'] = round(float(max(np.degrees(np.abs(
            np.array(r.state[JOINT_CTRL].q) - ARM_TUCK)).max() for r in self.robots)), 2)
        if released is not None:
            self.info['panel_shift_after_release_mm'] = round(
                1000 * float(np.linalg.norm(self.panel[:3, 3] - released[:3, 3])), 2)
            self.info['panel_final'] = self.panel[:3, 3].round(4).tolist()

    def execute_place(self, request, result, report):
        station = request.station
        self.phase_feedback = Place
        self.info = {'payload': {}, 'events': []}
        self.phase_log = []
        try:
            self.ready()
            self.require_panel_held()
            if self.normal_gains is None:
                raise RuntimeError('no grasp in this session')
            seen = None
            if self.perceived and ROBOTS[0] in self.seen_station:
                seen = self.station_alignment(station)
            self.lower()
            if seen is not None:
                seen = self.station_alignment(station)
            self.release(station)
        finally:
            report.update(self.info, **self.peaks(), phase_log=self.phase_log,
                          placement_error_perceived=seen)
        error = seen or self.info['placement_error_true']
        result.placement_error_cm = float(error['position_cm'])
        result.placement_error_deg = float(error['yaw_deg'])
        self.phase_feedback = None
        result.message = f'panel on stand {station}'


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--carry-gains', default=None)
    args, ros_args = parser.parse_known_args()
    args.record_period = 1.0
    if args.carry_gains is None:
        args.carry_gains = (get_package_share_directory('duopal_bringup')
                            + '/config/carry_gains.yaml')
    rclpy.init(args=ros_args)
    spin(TaskServer(args))
