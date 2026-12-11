import argparse
import csv
import json
import math
import os
import threading
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import SwitchController
from duopal_interfaces.msg import ArmControllerState, CartesianGoal
from geometry_msgs.msg import PoseArray, WrenchStamped
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter as RosParameter
from rclpy.time import Time
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINT_CTRL = 'arm_joint_impedance_controller'
CART_CTRL = 'arm_cartesian_impedance_controller'
Q_READY = [0.3, 0.2, -1.0, 1.2, 0.0, 0.6, 0.0]
FINGER_OPEN = 0.04
FINGER_CLOSE = 0.005
PREGRASP_OFFSET = 0.10
FINGER_LENGTH = 0.10
GRASP_DEPTH = 0.04
LIFT = 0.03
PAYLOAD_MASS = 0.5


def quat_to_mat(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def mat_to_quat(m):
    t = np.trace(m)
    if t > 0:
        s = 2.0 * math.sqrt(t + 1.0)
        q = [(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s]
    else:
        i = int(np.argmax(np.diag(m)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * math.sqrt(1.0 + m[i, i] - m[j, j] - m[k, k])
        q = [0.0] * 4
        q[i] = 0.25 * s
        q[j] = (m[j, i] + m[i, j]) / s
        q[k] = (m[k, i] + m[i, k]) / s
        q[3] = (m[k, j] - m[j, k]) / s
    q = np.array(q)
    return q / np.linalg.norm(q)


def transform(p, q):
    t = np.eye(4)
    t[:3, :3] = quat_to_mat(q)
    t[:3, 3] = p
    return t


def duration(sec):
    return Duration(sec=int(sec), nanosec=int((sec % 1) * 1e9))


class GraspTest(Node):
    def __init__(self, ns, robot_pose, out_dir):
        super().__init__('single_grasp_test', parameter_overrides=[
            RosParameter('use_sim_time', RosParameter.Type.BOOL, True)])
        self.ns = ns
        self.robot_pose = robot_pose
        self.out_dir = out_dir
        self.phase = 'init'
        self.phase_log = []
        self.lock = threading.Lock()
        self.state = {}
        self.panel = None
        self.wrench = np.zeros(6)
        self.rows = []
        self.last_row_t = -1.0
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        for ctrl in (JOINT_CTRL, CART_CTRL):
            self.create_subscription(ArmControllerState, f'/{ns}/{ctrl}/state',
                                     lambda m, c=ctrl: self.on_state(m, c), 200)
        self.panel_state = None
        self.create_subscription(String, f'/{ns}/panel/state', self.on_panel_state, 10)
        self.create_subscription(PoseArray, '/glass_panel/pose', self.on_panel, 20)
        self.create_subscription(WrenchStamped, f'/{ns}/ft/wrench_compensated', self.on_wrench, 50)
        self.joint_pub = self.create_publisher(
            JointTrajectoryPoint, f'/{ns}/{JOINT_CTRL}/joint_goal', 10)
        self.cart_pub = self.create_publisher(
            CartesianGoal, f'/{ns}/{CART_CTRL}/cartesian_goal', 10)
        self.gripper_pub = self.create_publisher(
            JointTrajectory, f'/{ns}/gripper_controller/joint_trajectory', 10)
        self.attach_pub = self.create_publisher(Empty, f'/{ns}/panel/attach', 10)
        self.detach_pub = self.create_publisher(Empty, f'/{ns}/panel/detach', 10)
        self.switch_cli = self.create_client(SwitchController, f'/{ns}/controller_manager/switch_controller')
        self.zero_cli = self.create_client(Trigger, f'/{ns}/ft_processor/zero')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_state(self, msg, ctrl):
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        with self.lock:
            self.state[ctrl] = msg
            if ctrl != CART_CTRL and self.phase not in ('init', 'ready'):
                return
            if t - self.last_row_t < 0.01:
                return
            self.last_row_t = t
            e, r = msg.ee_pose, msg.ee_pose_ref
            pn = self.panel
            self.rows.append([t, self.phase, ctrl,
                              e.position.x, e.position.y, e.position.z,
                              r.position.x, r.position.y, r.position.z, msg.clamp_count,
                              *self.wrench, *(pn if pn is not None else [float('nan')] * 7)])

    def on_panel_state(self, msg):
        self.panel_state = msg.data
        self.get_logger().info(f'[{self.now():8.2f}] panel/state: {msg.data}')

    def on_panel(self, msg):
        p = msg.poses[0]
        with self.lock:
            self.panel = [p.position.x, p.position.y, p.position.z,
                          p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]

    def on_wrench(self, msg):
        w = msg.wrench
        with self.lock:
            self.wrench = np.array([w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z])

    def sleep(self, dt):
        t0 = self.now()
        end = time.time() + 40.0 * dt + 10.0
        while self.now() - t0 < dt and time.time() < end:
            time.sleep(0.005)

    def wait_for(self, cond, timeout):
        end = time.time() + timeout
        while not cond() and time.time() < end:
            time.sleep(0.05)
        return cond()

    def begin(self, name):
        self.phase = name
        self.phase_log.append((name, self.now()))
        self.get_logger().info(f'[{self.now():8.2f}] {name}')

    def call(self, client, request, timeout=15.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'service {client.srv_name} unavailable')
        future = client.call_async(request)
        if not self.wait_for(future.done, timeout):
            raise RuntimeError(f'service {client.srv_name} timed out')
        return future.result()

    def set_params(self, ctrl, **values):
        cli = self.create_client(SetParameters, f'/{self.ns}/{ctrl}/set_parameters')
        req = SetParameters.Request()
        for name, v in values.items():
            pv = ParameterValue()
            if isinstance(v, (list, tuple, np.ndarray)):
                pv.type = ParameterType.PARAMETER_DOUBLE_ARRAY
                pv.double_array_value = [float(x) for x in v]
            else:
                pv.type = ParameterType.PARAMETER_DOUBLE
                pv.double_value = float(v)
            req.parameters.append(Parameter(name=name, value=pv))
        res = self.call(cli, req)
        if not all(r.successful for r in res.results):
            raise RuntimeError(f'set_parameters failed: {[r.reason for r in res.results]}')

    def switch_to_cartesian(self):
        req = SwitchController.Request()
        req.deactivate_controllers = [JOINT_CTRL]
        req.activate_controllers = [CART_CTRL]
        req.strictness = SwitchController.Request.STRICT
        if not self.call(self.switch_cli, req).ok:
            raise RuntimeError('controller switch failed')

    def joint_goal(self, q, dur):
        m = JointTrajectoryPoint()
        m.positions = [float(x) for x in q]
        m.time_from_start = duration(dur)
        self.joint_pub.publish(m)

    def gripper(self, position, dur):
        m = JointTrajectory()
        m.joint_names = ['gripper_right_finger_joint', 'gripper_left_finger_joint']
        pt = JointTrajectoryPoint()
        pt.positions = [float(position)] * 2
        pt.time_from_start = duration(dur)
        m.points = [pt]
        self.gripper_pub.publish(m)

    def cart_goal(self, p, quat, dur):
        m = CartesianGoal()
        m.pose.header.frame_id = 'torso_lift_link'
        (m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z) = [float(x) for x in p]
        (m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z,
         m.pose.pose.orientation.w) = [float(x) for x in quat]
        m.duration = duration(dur)
        self.cart_pub.publish(m)

    def move(self, p, quat, dur, settle=1.0, tol=0.01):
        self.cart_goal(p, quat, dur)
        self.sleep(dur)
        goal = np.asarray(p)
        self.wait_for(lambda: np.linalg.norm(self.ee_position() - goal) < tol, 5.0)
        self.sleep(settle)

    def ee_position(self):
        e = self.state[CART_CTRL].ee_pose.position
        return np.array([e.x, e.y, e.z])

    def lookup(self, target, source):
        tf = self.tf_buffer.lookup_transform(target, source, Time())
        t, r = tf.transform.translation, tf.transform.rotation
        return transform([t.x, t.y, t.z], [r.x, r.y, r.z, r.w])

    def world_to_torso(self):
        x, y, yaw = self.robot_pose
        t_wo = np.eye(4)
        t_wo[:2, :2] = [[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]]
        t_wo[:2, 3] = [x, y]
        t_ot = self.lookup(f'{self.ns}/odom', f'{self.ns}/torso_lift_link')
        return np.linalg.inv(t_wo @ t_ot)

    def panel_in_torso(self):
        with self.lock:
            pn = list(self.panel)
        return self.world_to_torso() @ transform(pn[:3], pn[3:])

    def tilt_deg(self):
        with self.lock:
            pn = list(self.panel)
        z = quat_to_mat(pn[3:])[:, 2]
        return math.degrees(math.acos(min(1.0, abs(z[2]))))

    def summarize(self):
        names = [n for n, _ in self.phase_log]
        starts = [t for _, t in self.phase_log]
        ends = starts[1:] + [self.now()]
        summary = {}
        with self.lock:
            rows = [r for r in self.rows if r[2] == CART_CTRL]
        for name, t0, t1 in zip(names, starts, ends):
            sel = [r for r in rows if t0 <= r[0] < t1 and r[1] == name]
            if not sel:
                continue
            a = np.array([r[3:] for r in sel], dtype=float)
            err = np.linalg.norm(a[:, 0:3] - a[:, 3:6], axis=1) * 100.0
            wr = a[:, 7:13]
            pn = a[:, 13:20]
            tilt = [math.degrees(math.acos(min(1.0, abs(quat_to_mat(q)[2, 2]))))
                    for q in pn[:, 3:] if not np.isnan(q).any()]
            summary[name] = {
                'duration_s': round(t1 - t0, 2),
                'ee_err_cm_mean': round(float(err.mean()), 3),
                'ee_err_cm_max': round(float(err.max()), 3),
                'clamp_count_end': int(a[-1, 6]),
                'wrench_mean': wr.mean(0).round(3).tolist(),
                'wrench_std': wr.std(0).round(3).tolist(),
                'wrench_absmax': np.abs(wr).max(0).round(3).tolist(),
                'panel_tilt_deg_max': round(max(tilt), 3) if tilt else None,
                'panel_pos_end': pn[-1, :3].round(4).tolist()}
        return summary

    def save(self, summary):
        os.makedirs(self.out_dir, exist_ok=True)
        with open(os.path.join(self.out_dir, 'grasp_summary.json'), 'w') as f:
            json.dump({'phases': summary, 'phase_log': self.phase_log}, f, indent=1)
        with open(os.path.join(self.out_dir, 'grasp_log.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'phase', 'ctrl', 'ee_x', 'ee_y', 'ee_z', 'ref_x', 'ref_y', 'ref_z',
                        'clamp', 'fx', 'fy', 'fz', 'tx', 'ty', 'tz',
                        'pan_x', 'pan_y', 'pan_z', 'pan_qx', 'pan_qy', 'pan_qz', 'pan_qw'])
            with self.lock:
                w.writerows(self.rows)

    def run(self, payload):
        if not self.wait_for(lambda: JOINT_CTRL in self.state and self.panel is not None, 120.0):
            raise RuntimeError('no controller state or panel pose')
        self.begin('ready')
        self.joint_goal(Q_READY, 5.0)
        self.sleep(8.0)
        self.begin('switch_cartesian')
        self.switch_to_cartesian()
        self.sleep(1.5)
        if not self.wait_for(lambda: CART_CTRL in self.state, 10.0):
            raise RuntimeError('no cartesian controller state')
        self.begin('open_gripper')
        self.gripper(FINGER_OPEN, 2.0)
        self.sleep(2.5)

        t_tw = self.world_to_torso()
        panel = self.panel_in_torso()
        xp, zp = panel[:3, 0], panel[:3, 2]
        z_gl, x_gl = -xp, zp
        r_gl = np.column_stack([x_gl, np.cross(z_gl, x_gl), z_gl])
        r_glgf = self.lookup(f'{self.ns}/gripper_link', f'{self.ns}/gripper_grasping_frame')[:3, :3]
        r_ee = r_gl @ r_glgf
        quat = mat_to_quat(r_ee)
        edge = panel[:3, 3] - 0.5 * xp
        self.get_logger().info(f'panel in torso frame: {panel[:3, 3].round(4).tolist()}, '
                               f'ee quat {quat.round(4).tolist()}')

        self.begin('pregrasp')
        pregrasp = edge - (PREGRASP_OFFSET + FINGER_LENGTH) * xp
        side = pregrasp.copy()
        side[1] = self.ee_position()[1]
        self.move(side, quat, 7.0, settle=1.0)
        self.move(pregrasp, quat, 5.0, settle=2.0)
        self.begin('zero_ft')
        res = self.call(self.zero_cli, Trigger.Request())
        self.get_logger().info(f'zero: {res.message}')
        self.sleep(1.0)
        self.begin('grasp_approach')
        self.move(edge - (FINGER_LENGTH - GRASP_DEPTH) * xp, quat, 3.0, settle=1.0)
        self.begin('close_gripper')
        self.gripper(FINGER_CLOSE, 1.5)
        self.sleep(2.5)
        self.attach_pub.publish(Empty())
        self.sleep(0.5)
        if self.panel_state != 'attached':
            self.get_logger().warn('panel/state is not attached after attach')
        tip = self.ee_position()
        if payload:
            self.begin('payload_on')
            panel_now = self.panel_in_torso()
            grasp_point = panel_now[:3, 3] - 0.5 * panel_now[:3, 0]
            com = r_ee.T @ (grasp_point - tip)
            self.get_logger().info(f'payload com in tip frame: {com.round(4).tolist()}')
            for ctrl in (JOINT_CTRL, CART_CTRL):
                self.set_params(ctrl, payload_mass=PAYLOAD_MASS, payload_com=com)
            self.sleep(1.0)
        self.begin('lift')
        up = np.array([0.0, 0.0, LIFT])
        self.move(tip + up, quat, 3.0, settle=0.5)
        self.begin('hold')
        self.sleep(5.0)
        self.begin('lower')
        self.move(tip, quat, 3.0, settle=1.0)
        if payload:
            for ctrl in (JOINT_CTRL, CART_CTRL):
                self.set_params(ctrl, payload_mass=0.0, payload_com=[0.0, 0.0, 0.0])
        self.begin('release')
        self.detach_pub.publish(Empty())
        self.sleep(0.5)
        self.gripper(FINGER_OPEN, 1.5)
        self.sleep(2.5)
        self.begin('retreat')
        self.move(tip - (PREGRASP_OFFSET + GRASP_DEPTH) * xp, quat, 3.0, settle=1.0)
        self.begin('done')
        self.sleep(0.5)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--ns', default='tiago_1')
    parser.add_argument('--payload', action='store_true')
    parser.add_argument('--robot-pose', type=float, nargs=3, default=[0.0, 0.0, 0.0],
                        metavar=('X', 'Y', 'YAW'))
    parser.add_argument('--out', default='/tmp/grasp_test')
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = GraspTest(args.ns, args.robot_pose, args.out)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        node.run(args.payload)
    finally:
        summary = node.summarize()
        node.save(summary)
        print(json.dumps(summary, indent=1))
        executor.shutdown()
        rclpy.try_shutdown()
