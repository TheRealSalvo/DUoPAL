"""Two robots grasp the panel, lift it and carry it: leader scripted, follower in admittance."""
import argparse
import csv
import json
import math
import os
import subprocess
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import SwitchController
from duopal_interfaces.msg import ArmControllerState, CartesianGoal, PanelMonitorState
from geometry_msgs.msg import PoseArray, Twist, WrenchStamped
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter as RosParameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Empty, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from duopal_coordination.geometry import pose_matrix, roll_pitch_yaw, tf_matrix, wrap
from duopal_coordination.single_grasp_test import (CART_CTRL, FINGER_CLOSE, FINGER_LENGTH,
                                                   FINGER_OPEN, GRASP_DEPTH, JOINT_CTRL,
                                                   PREGRASP_OFFSET, duration, mat_to_quat)

LEADER, FOLLOWER = 'tiago_1', 'tiago_2'
ROBOTS = (LEADER, FOLLOWER)
Q_CARRY = np.array([0.161, 0.681, -1.435, 1.723, 1.446, 0.278, 0.811])
CARRY_HEIGHT = 0.85
ARM_JOINTS = [f'arm_{i}_joint' for i in range(1, 8)]
EXPECTED_MASS, MASS_TOLERANCE = 0.5, 0.1
WRENCH_TOPIC = '/world/duopal_carry_test/wrench'
PANEL_LINK = 'name: "glass_panel::panel_link", type: LINK'


class Broken(Exception):
    pass


def point(p):
    return np.array([p.x, p.y, p.z])


class Robot:
    def __init__(self, node, ns):
        self.ns = ns
        self.state = {}
        self.wrench = np.zeros(6)
        self.cmd = np.zeros(3)
        self.base = None
        self.panel_state = None
        self.limits = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for ctrl in (JOINT_CTRL, CART_CTRL):
            node.create_subscription(ArmControllerState, f'/{ns}/{ctrl}/state',
                                     lambda m, c=ctrl: self.state.__setitem__(c, m), 1)
        node.create_subscription(WrenchStamped, f'/{ns}/ft/wrench_compensated', self.on_wrench, 1)
        node.create_subscription(Twist, f'/{ns}/mobile_base_controller/reference_unstamped',
                                 self.on_cmd, 10)
        node.create_subscription(PoseArray, f'/{ns}/ground_truth',
                                 lambda m: setattr(self, 'base', pose_matrix(m.poses[0])), 1)
        node.create_subscription(String, f'/{ns}/panel/state',
                                 lambda m: setattr(self, 'panel_state', m.data), 10)
        node.create_subscription(String, f'/{ns}/robot_description', self.on_description, latched)
        self.cart_pub = node.create_publisher(
            CartesianGoal, f'/{ns}/{CART_CTRL}/cartesian_goal', 10)
        self.gripper_pub = node.create_publisher(
            JointTrajectory, f'/{ns}/gripper_controller/joint_trajectory', 10)
        self.coop_pub = node.create_publisher(Twist, f'/{ns}/coop/cmd_vel', 10)
        self.attach_pub = node.create_publisher(Empty, f'/{ns}/panel/attach', 10)
        self.detach_pub = node.create_publisher(Empty, f'/{ns}/panel/detach', 10)
        self.switch = node.create_client(SwitchController,
                                         f'/{ns}/controller_manager/switch_controller')
        self.zero = node.create_client(Trigger, f'/{ns}/ft_processor/zero')
        self.estimate = node.create_client(Trigger, f'/{ns}/payload_estimator/estimate')
        self.apply = node.create_client(Trigger, f'/{ns}/payload_estimator/apply')
        self.clear = node.create_client(Trigger, f'/{ns}/payload_estimator/clear')
        self.get_params = node.create_client(GetParameters, f'/{ns}/{CART_CTRL}/get_parameters')
        self.set_params = node.create_client(SetParameters, f'/{ns}/{CART_CTRL}/set_parameters')

    def on_wrench(self, msg):
        f, t = msg.wrench.force, msg.wrench.torque
        self.wrench = np.array([f.x, f.y, f.z, t.x, t.y, t.z])

    def on_cmd(self, msg):
        self.cmd = np.array([msg.linear.x, msg.linear.y, msg.angular.z])

    def on_description(self, msg):
        limits = {j.get('name'): float(j.find('limit').get('effort'))
                  for j in ET.fromstring(msg.data).findall('joint') if j.get('name') in ARM_JOINTS}
        self.limits = np.array([limits[n] for n in ARM_JOINTS])

    def ee(self):
        return point(self.state[CART_CTRL].ee_pose.position)

    def ref(self):
        return point(self.state[CART_CTRL].ee_pose_ref.position)


class DualCarry(Node):
    def __init__(self, args, name='dual_carry_test'):
        super().__init__(name, parameter_overrides=[
            RosParameter('use_sim_time', RosParameter.Type.BOOL, True)])
        self.args = args
        self.phase = 'init'
        self.phase_log = []
        self.rows = []
        self.recording = False
        self.panel = None
        self.monitor = None
        self.break_info = None
        self.abort_on_break = True
        self.drive = None
        self.reference = None
        self.info = {'payload': {}, 'events': []}
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.robots = [Robot(self, ns) for ns in ROBOTS]
        self.create_subscription(PoseArray, '/glass_panel/pose',
                                 lambda m: setattr(self, 'panel', pose_matrix(m.poses[0])), 1)
        self.create_subscription(PanelMonitorState, '/panel_monitor/state', self.on_monitor, 1)
        self.arm_cli = self.create_client(Trigger, '/fragility_monitor/arm')
        self.disarm_cli = self.create_client(Trigger, '/fragility_monitor/disarm')
        self.tare_cli = self.create_client(Trigger, f'/{FOLLOWER}/follower_admittance/zero')
        self.enable_cli = self.create_client(SetBool, f'/{FOLLOWER}/follower_admittance/enable')
        self.create_timer(0.02, self.drive_leader)
        self.create_timer(getattr(args, 'record_period', 0.01), self.record)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def log(self, text):
        self.get_logger().info(f'[{self.now():8.2f}] {text}')

    def begin(self, name):
        self.phase = name
        self.phase_log.append((name, self.now()))
        self.log(name)

    def on_monitor(self, msg):
        self.monitor = msg
        if msg.broken and self.break_info is None:
            self.break_info = {'t': msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec,
                               'phase': self.phase, 'reason': msg.reason}

    def check_break(self):
        if self.break_info is not None and self.abort_on_break:
            raise Broken(self.break_info['reason'])

    def sleep(self, dt):
        t0 = self.now()
        end = time.time() + 40.0 * dt + 20.0
        while self.now() - t0 < dt and time.time() < end:
            self.check_break()
            time.sleep(0.005)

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

    def trigger(self, client, label):
        res = self.call(client, Trigger.Request())
        self.log(f'{label}: {res.message}')
        return res

    def enable_admittance(self, on):
        self.log(f'admittance: {self.call(self.enable_cli, SetBool.Request(data=on)).message}')

    def gains(self, robot):
        res = self.call(robot.get_params, GetParameters.Request(names=['kx', 'dx']))
        return {n: list(v.double_array_value) for n, v in zip(('kx', 'dx'), res.values)}

    def set_gains(self, gains):
        for robot, values in zip(self.robots, gains):
            req = SetParameters.Request(parameters=[
                Parameter(name=n, value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                    double_array_value=[float(x) for x in values[n]])) for n in ('kx', 'dx')])
            res = self.call(robot.set_params, req)
            if not all(r.successful for r in res.results):
                raise RuntimeError(f'set gains failed: {[r.reason for r in res.results]}')
        self.log(f'gains: {gains[0]}')

    def cart_goal(self, robot, p, quat, dur):
        m = CartesianGoal(duration=duration(dur))
        m.pose.header.frame_id = 'torso_lift_link'
        (m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z) = map(float, p)
        (m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z,
         m.pose.pose.orientation.w) = map(float, quat)
        robot.cart_pub.publish(m)

    def move(self, targets, quats, dur, settle=1.0, tol=0.01):
        for robot, p, quat in zip(self.robots, targets, quats):
            self.cart_goal(robot, p, quat, dur)
        self.sleep(dur)
        self.wait_for(lambda: all(np.linalg.norm(r.ee() - p) < tol
                                  for r, p in zip(self.robots, targets)), 5.0)
        self.sleep(settle)

    def gripper(self, position, dur):
        for robot in self.robots:
            pt = JointTrajectoryPoint(positions=[float(position)] * 2,
                                      time_from_start=duration(dur))
            robot.gripper_pub.publish(JointTrajectory(
                joint_names=['gripper_right_finger_joint', 'gripper_left_finger_joint'],
                points=[pt]))

    def lookup(self, target, source):
        return tf_matrix(self.tf_buffer.lookup_transform(target, source, Time()))

    def drive_leader(self):
        if self.drive is None or self.break_info is not None and self.abort_on_break:
            return
        cmd = Twist()
        if self.drive[0] == 'velocity':
            cmd.linear.x, cmd.linear.y = self.drive[1], self.drive[2]
        else:
            centre, omega = self.drive[1], self.drive[2]
            base = self.robots[0].base
            r = base[:2, 3] - centre
            v = omega * np.array([-r[1], r[0]])
            v = base[:2, :2].T @ v
            cmd.linear.x, cmd.linear.y, cmd.angular.z = float(v[0]), float(v[1]), float(omega)
        self.robots[0].coop_pub.publish(cmd)

    def formation(self):
        """Grasp point positions the arms would hold if unloaded (base ground truth + reference)."""
        points = [(r.base @ r.base_to_torso @ np.append(r.ref(), 1.0))[:3] for r in self.robots]
        actual = [(r.base @ r.base_to_torso @ np.append(r.ee(), 1.0))[:3] for r in self.robots]
        rel = self.panel[:3, :3].T @ (points[1] - points[0])
        return float(np.linalg.norm(points[1] - points[0])), rel, float(
            np.linalg.norm(actual[1] - actual[0]))

    def set_reference(self):
        dist, rel, _ = self.formation()
        leader, follower = self.robots[0].base, self.robots[1].base
        self.reference = {'dist': dist, 'rel': rel,
                          'follower_in_leader': np.linalg.inv(leader) @ follower,
                          'yaw': wrap(roll_pitch_yaw(self.panel)[2] - roll_pitch_yaw(leader)[2])}

    def record(self):
        if not self.recording or self.panel is None:
            return
        state = [r.state.get(CART_CTRL) for r in self.robots]
        if any(s is None or r.base is None for s, r in zip(state, self.robots)):
            return
        row = {'t': self.now(), 'phase': self.phase}
        for i, (robot, s) in enumerate(zip(self.robots, state), 1):
            q = np.array(s.q)
            e, ref = point(s.ee_pose.position), point(s.ee_pose_ref.position)
            row[f'r{i}_ee_err'] = float(np.linalg.norm(e - ref))
            row[f'r{i}_clamp'] = s.clamp_count
            for j in range(7):
                row[f'r{i}_q{j + 1}'] = q[j]
                row[f'r{i}_util{j + 1}'] = abs(s.tau[j]) / robot.limits[j]
            for k, name in enumerate(('fx', 'fy', 'fz', 'tx', 'ty', 'tz')):
                row[f'r{i}_{name}'] = robot.wrench[k]
            row[f'r{i}_vx'], row[f'r{i}_vy'], row[f'r{i}_wz'] = robot.cmd
            row[f'r{i}_x'], row[f'r{i}_y'] = robot.base[0, 3], robot.base[1, 3]
            row[f'r{i}_yaw'] = roll_pitch_yaw(robot.base)[2]
        yaw = roll_pitch_yaw(self.panel)[2]
        row.update(panel_x=self.panel[0, 3], panel_y=self.panel[1, 3], panel_z=self.panel[2, 3],
                   panel_yaw=yaw)
        m = self.monitor
        row.update(f_int=m.f_int if m else math.nan, tilt=m.tilt if m else math.nan,
                   broken=int(m.broken) if m else 0)
        ref = self.reference
        if ref is not None:
            dist, rel, actual = self.formation()
            ideal = self.robots[0].base @ ref['follower_in_leader']
            leader_yaw = roll_pitch_yaw(self.robots[0].base)[2]
            row.update(formation_dist=dist - ref['dist'],
                       formation_vec=float(np.linalg.norm(rel - ref['rel'])),
                       grasp_distance=actual,
                       panel_leader_yaw=wrap(yaw - leader_yaw - ref['yaw']),
                       follower_lag=float(np.linalg.norm(
                           self.robots[1].base[:2, 3] - ideal[:2, 3])))
        else:
            row.update(formation_dist=math.nan, formation_vec=math.nan, grasp_distance=math.nan,
                       panel_leader_yaw=math.nan, follower_lag=math.nan)
        self.rows.append(row)

    def wait_ready(self):
        self.wait_for(lambda: self.panel is not None and all(
            JOINT_CTRL in r.state and r.base is not None and r.limits is not None
            for r in self.robots), 180.0, 'controller states, ground truth and panel pose')
        self.wait_for(lambda: 'panel_release' not in self.get_node_names(), 120.0,
                      'panel release')
        self.sleep(3.0)
        for r in self.robots:
            r.base_to_torso = self.lookup(f'{r.ns}/base_footprint', f'{r.ns}/torso_lift_link')
        self.info['spawn_base_poses'] = {
            r.ns: [round(float(r.base[0, 3]), 4), round(float(r.base[1, 3]), 4),
                   round(math.degrees(roll_pitch_yaw(r.base)[2]), 2)] for r in self.robots}
        self.log(f'base poses {self.info["spawn_base_poses"]}')

    def world_torso(self, robot):
        return self.lookup('world', f'{robot.ns}/torso_lift_link')

    def panel_in_torso(self, robot):
        return np.linalg.inv(self.world_torso(robot)) @ self.panel

    def panel_heights(self):
        """Height of the panel before the lift, as each robot knows it."""
        return [float(self.panel[2, 3])] * len(self.robots)

    def check_grasp(self):
        pass

    def grasp(self):
        self.begin('posture')
        off = max(np.degrees(np.abs(np.array(r.state[JOINT_CTRL].q) - Q_CARRY)).max()
                  for r in self.robots)
        self.info['posture_error_deg'] = round(float(off), 2)
        if off > 5.0:
            raise RuntimeError(f'arms are {off:.1f} deg from carry pose #2')
        self.sleep(1.0)
        self.begin('switch_cartesian')
        for robot in self.robots:
            req = SwitchController.Request(
                deactivate_controllers=[JOINT_CTRL], activate_controllers=[CART_CTRL],
                strictness=SwitchController.Request.STRICT)
            if not self.call(robot.switch, req).ok:
                raise RuntimeError('controller switch failed')
        self.wait_for(lambda: all(CART_CTRL in r.state for r in self.robots), 10.0,
                      'cartesian state')
        self.recording = True
        self.begin('open_gripper')
        self.gripper(FINGER_OPEN, 2.0)
        self.sleep(2.5)

        for r in self.robots:
            torso = self.panel_in_torso(r)
            axis, up = torso[:3, 0].copy(), torso[:3, 2]
            if axis[0] < 0.0:
                axis = -axis
            z_gl = -axis
            r_gl = np.column_stack([up, np.cross(z_gl, up), z_gl])
            r_glgf = self.lookup(f'{r.ns}/gripper_link', f'{r.ns}/gripper_grasping_frame')[:3, :3]
            r.quat = mat_to_quat(r_gl @ r_glgf)
            r.axis = axis
            r.edge = torso[:3, 3] - 0.5 * axis
        quats = [r.quat for r in self.robots]
        self.begin('pregrasp')
        pre = [r.edge - (PREGRASP_OFFSET + FINGER_LENGTH) * r.axis for r in self.robots]
        above = [np.array([p[0], p[1], r.ee()[2]]) for p, r in zip(pre, self.robots)]
        self.move(above, quats, 5.0, settle=1.0)
        self.move(pre, quats, 4.0, settle=2.0)
        self.begin('zero_ft')
        for r in self.robots:
            self.trigger(r.zero, f'{r.ns} zero')
        self.sleep(1.0)
        self.begin('grasp_approach')
        grasp = [r.edge - (FINGER_LENGTH - GRASP_DEPTH) * r.axis for r in self.robots]
        self.move(grasp, quats, 3.0, settle=1.0)
        self.begin('close_gripper')
        self.gripper(FINGER_CLOSE, 1.5)
        self.sleep(2.5)
        self.check_grasp()
        self.begin('attach')
        before = self.panel.copy()
        for r in self.robots:
            r.panel_state = None
            r.attach_pub.publish(Empty())
        self.wait_for(lambda: all(r.panel_state == 'attached' for r in self.robots), 10.0,
                      'attach')
        self.trigger(self.arm_cli, 'monitor')
        self.sleep(1.0)
        self.info['panel_shift_attach_mm'] = round(
            1000 * float(np.linalg.norm(self.panel[:3, 3] - before[:3, 3])), 3)

    def lift(self):
        self.begin('lift')
        ups = [np.array([0.0, 0.0, CARRY_HEIGHT - z]) for z in self.panel_heights()]
        self.grasp_refs = [r.ref() for r in self.robots]
        self.info['lift_m'] = [round(float(up[2]), 4) for up in ups]
        self.move([p + up for p, up in zip(self.grasp_refs, ups)], [r.quat for r in self.robots], 4.0,
                  settle=0.0, tol=0.05)
        self.begin('hold')
        self.sleep(3.0)
        self.begin('carry_gains')
        self.normal_gains = [self.gains(r) for r in self.robots]
        with open(self.args.carry_gains) as f:
            carry = yaml.safe_load(f)
        self.set_gains([carry, carry])
        self.sleep(2.0)
        self.begin('tare_follower')
        self.trigger(self.tare_cli, 'follower zero')
        self.begin('payload')
        results = [self.trigger(r.estimate, f'{r.ns} estimate') for r in self.robots]
        estimates = [json.loads(res.message) if res.success else None for res in results]
        consistent = all(e is not None and abs(e['mass'] - EXPECTED_MASS) <= MASS_TOLERANCE
                         for e in estimates)
        self.info['payload'] = {'estimates': dict(zip(ROBOTS, estimates)), 'applied': consistent}
        if consistent:
            for r in self.robots:
                self.trigger(r.apply, f'{r.ns} apply')
        else:
            self.log('payload estimate not consistent, continuing without')
        self.sleep(3.0)
        self.begin('hold_carry')
        self.sleep(5.0)
        q = {r.ns: np.degrees(np.array(r.state[CART_CTRL].q) - Q_CARRY) for r in self.robots}
        self.info['joint_distance_to_carry_pose_deg'] = {
            ns: {'per_joint': d.round(1).tolist(), 'max': round(float(np.abs(d).max()), 1)}
            for ns, d in q.items()}
        self.info['panel_after_lift'] = self.panel[:3, 3].round(4).tolist()
        self.set_reference()

    def push_check(self):
        self.enable_admittance(True)
        self.begin('push_settle')
        self.sleep(3.0)
        for axis in ('x', 'y'):
            self.begin(f'push_{axis}')
            wrench = f'entity: {{{PANEL_LINK}}}, wrench: {{force: {{{axis}: {self.args.push}}}}}'
            subprocess.run(['ign', 'topic', '-t', f'{WRENCH_TOPIC}/persistent', '-m',
                            'ignition.msgs.EntityWrench', '-p', wrench], check=True)
            self.sleep(2.0)
            subprocess.run(['ign', 'topic', '-t', f'{WRENCH_TOPIC}/clear', '-m',
                            'ignition.msgs.Entity', '-p', PANEL_LINK], check=True)
            self.begin(f'release_{axis}')
            self.sleep(4.0)
        self.enable_admittance(False)

    def segment(self, name, drive, seconds):
        self.begin(name)
        self.drive = drive
        self.sleep(seconds)
        self.drive = None
        self.begin(f'{name}_stop')
        self.sleep(3.0)

    def carry(self):
        a = self.args
        self.begin('enable_admittance')
        self.enable_admittance(True)
        self.sleep(1.0)
        self.segment('sideways', ('velocity', 0.0, a.speed), a.sideways / a.speed)
        self.segment('forward', ('velocity', a.speed, 0.0), a.forward / a.speed)
        self.segment('rotate', ('rotate', self.panel[:2, 3].copy(), math.copysign(a.omega, a.angle)),
                     math.radians(abs(a.angle)) / a.omega)
        self.enable_admittance(False)

    def set_down(self):
        self.begin('restore_gains')
        self.set_gains(self.normal_gains)
        self.sleep(2.0)
        quats = [r.quat for r in self.robots]
        self.begin('lower')
        self.move(self.grasp_refs, quats, 4.0, settle=1.0, tol=0.05)
        for r in self.robots:
            self.trigger(r.clear, f'{r.ns} payload clear')
        self.begin('release')
        self.trigger(self.disarm_cli, 'monitor')
        for r in self.robots:
            r.panel_state = None
            r.detach_pub.publish(Empty())
        self.sleep(0.5)
        self.info['detached'] = [r.panel_state for r in self.robots]
        self.gripper(FINGER_OPEN, 1.5)
        self.sleep(2.5)
        self.begin('retreat')
        self.move([p - (PREGRASP_OFFSET + GRASP_DEPTH) * r.axis
                   for p, r in zip(self.grasp_refs, self.robots)], quats, 3.0, settle=1.0,
                  tol=0.05)

    def stop_all(self):
        self.drive = None
        self.enable_admittance(False)
        for r in self.robots:
            if CART_CTRL in r.state:
                q = r.state[CART_CTRL].ee_pose_ref.orientation
                self.cart_goal(r, r.ref(), [q.x, q.y, q.z, q.w], 0.05)

    def run(self):
        self.wait_ready()
        start_wall, start_sim = time.time(), self.now()
        try:
            self.grasp()
            self.lift()
            if self.args.push:
                self.push_check()
            elif not self.args.no_carry:
                self.carry()
            self.set_down()
            self.info['result'] = 'completed'
        except Broken as e:
            self.info['result'] = 'failed: panel broken'
            self.info['break'] = self.break_info
            self.get_logger().error(f'run failed, panel broken: {e}')
            self.abort_on_break = False
            self.stop_all()
            self.begin('broken')
            self.abort_on_break = True
            end = self.now() + 4.0
            while self.now() < end:
                time.sleep(0.02)
            self.info['panel_state_after_break'] = [r.panel_state for r in self.robots]
            self.info['panel_after_break'] = self.panel[:3, 3].round(4).tolist()
        finally:
            self.info['rtf'] = round((self.now() - start_sim) / (time.time() - start_wall), 3)
        self.recording = False
        self.begin('done')

    def summarize(self):
        rows = list(self.rows)
        summary = dict(self.info, phase_log=self.phase_log, phases={})
        if not rows:
            return summary
        col = lambda sel, k: np.array([r[k] for r in sel], dtype=float)
        rms = lambda v: float(np.sqrt(np.mean(v ** 2)))

        def stats(sel):
            f = col(sel, 'f_int')
            out = {'f_int_mean_N': round(float(np.mean(f)), 3),
                   'f_int_rms_N': round(rms(f), 3),
                   'f_int_absmax_N': round(float(np.abs(f).max()), 3),
                   'tilt_max_deg': round(math.degrees(col(sel, 'tilt').max()), 3),
                   'panel_end': [round(float(sel[-1][k]), 4)
                                 for k in ('panel_x', 'panel_y', 'panel_z')]}
            if not np.isnan(col(sel, 'formation_dist')).all():
                out.update(
                    formation_dist_max_mm=round(
                        1000 * float(np.nanmax(np.abs(col(sel, 'formation_dist')))), 2),
                    formation_vec_max_mm=round(
                        1000 * float(np.nanmax(col(sel, 'formation_vec'))), 2),
                    panel_leader_yaw_max_deg=round(
                        math.degrees(float(np.nanmax(np.abs(col(sel, 'panel_leader_yaw'))))), 3),
                    follower_lag_max_mm=round(
                        1000 * float(np.nanmax(col(sel, 'follower_lag'))), 2),
                    follower_lag_end_mm=round(1000 * float(sel[-1]['follower_lag']), 2))
            for i, ns in enumerate(ROBOTS, 1):
                util = np.array([col(sel, f'r{i}_util{j}') for j in range(1, 8)])
                out[ns] = {
                    'ee_err_cm_mean': round(100 * float(col(sel, f'r{i}_ee_err').mean()), 3),
                    'ee_err_cm_max': round(100 * float(col(sel, f'r{i}_ee_err').max()), 3),
                    'clamp_delta': int(sel[-1][f'r{i}_clamp'] - sel[0][f'r{i}_clamp']),
                    'util_max': util.max(axis=1).round(2).tolist(),
                    'arm5_util_mean': round(float(util[4].mean()), 3),
                    'wrench_mean': [round(float(col(sel, f'r{i}_{k}').mean()), 3)
                                    for k in ('fx', 'fy', 'fz', 'tx', 'ty', 'tz')]}
            return out

        for name, _ in self.phase_log:
            sel = [r for r in rows if r['phase'] == name]
            if sel:
                summary['phases'][name] = stats(sel)
        attached = [r for r in rows if r['phase'] not in
                    ('open_gripper', 'pregrasp', 'zero_ft', 'grasp_approach', 'close_gripper',
                     'release', 'retreat', 'done')]
        if attached:
            summary['attached'] = stats(attached)
        if self.monitor is not None:
            summary['monitor_peak_f_int_N'] = round(self.monitor.peak_f_int, 3)
            summary['monitor_peak_tilt_deg'] = round(math.degrees(self.monitor.peak_tilt), 3)
        if self.break_info is not None:
            summary['stop_times'] = self.stop_times(rows, self.break_info['t'])
        return summary

    def stop_times(self, rows, t_break):
        """Time from the trip until the command is zero and until each base is at rest."""
        out = {}
        t = np.array([r['t'] for r in rows])
        for i, ns in enumerate(ROBOTS, 1):
            cmd = np.array([max(abs(r[f'r{i}_vx']), abs(r[f'r{i}_vy']), abs(r[f'r{i}_wz']))
                            for r in rows])
            xy = np.array([[r[f'r{i}_x'], r[f'r{i}_y']] for r in rows])
            lag = 5
            speed = np.zeros(len(rows))
            speed[lag:] = np.linalg.norm(xy[lag:] - xy[:-lag], axis=1) / np.maximum(
                t[lag:] - t[:-lag], 1e-3)
            after = t >= t_break

            def settled(values, limit):
                above = np.where(after & (values > limit))[0]
                return 0.0 if not len(above) else round(float(t[above[-1]] - t_break), 3)

            before = (t < t_break) & (t > t_break - 0.5)
            out[ns] = {'speed_before_m_s': round(float(speed[before].mean()), 3),
                       'command_zero_s': settled(cmd, 1e-6),
                       'speed_below_0.01_m_s_s': settled(speed, 0.01)}
        return out

    def save(self, summary):
        os.makedirs(self.args.out, exist_ok=True)
        with open(os.path.join(self.args.out, 'carry_summary.json'), 'w') as f:
            json.dump(summary, f, indent=1)
        rows = list(self.rows)
        if rows:
            with open(os.path.join(self.args.out, 'carry_log.csv'), 'w', newline='') as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0]))
                w.writeheader()
                w.writerows(rows)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', default='/tmp/dual_carry')
    parser.add_argument('--carry-gains', default=None)
    parser.add_argument('--no-carry', action='store_true', help='lift, hold and set down')
    parser.add_argument('--push', type=float, default=0.0,
                        help='instead of carrying, push the panel with this force [N]')
    parser.add_argument('--speed', type=float, default=0.1)
    parser.add_argument('--omega', type=float, default=0.1)
    parser.add_argument('--sideways', type=float, default=0.6)
    parser.add_argument('--forward', type=float, default=1.5)
    parser.add_argument('--angle', type=float, default=-30.0,
                        help='formation rotation [deg]; negative keeps the leader off the stand')
    args, ros_args = parser.parse_known_args()
    if args.carry_gains is None:
        args.carry_gains = os.path.join(
            get_package_share_directory('duopal_bringup'), 'config', 'carry_gains.yaml')
    rclpy.init(args=ros_args)
    node = DualCarry(args)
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
