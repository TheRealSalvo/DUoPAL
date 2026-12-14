"""Two robots grasp the panel, lift it and carry it: leader scripted, follower in admittance."""
import argparse
import csv
import json
import math
import os
import subprocess
import threading
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Empty

from duopal_coordination.carry import (FINGER_OPEN, GRASP_DEPTH, PREGRASP_OFFSET, ROBOTS,
                                       Broken, DualCarry, point, CART_CTRL, JOINT_CTRL)
from duopal_coordination.geometry import roll_pitch_yaw, wrap

WRENCH_TOPIC = '/world/duopal_carry_test/wrench'
PANEL_LINK = 'name: "glass_panel::panel_link", type: LINK'


class DualCarryTest(DualCarry):
    def __init__(self, args):
        super().__init__(args, name='dual_carry_test')
        self.rows = []
        self.drive = None
        self.reference = None
        self.create_timer(0.02, self.drive_leader)
        self.create_timer(0.01, self.record)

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
                     'release', 'retreat', 'tuck', 'done')]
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

    def stop_all(self):
        self.drive = None
        super().stop_all()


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
    node = DualCarryTest(args)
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
