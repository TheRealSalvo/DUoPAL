"""The two-robot carry: per-robot handles and the node that grasps and lifts the panel with both."""
import json
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import SwitchController
from geometry_msgs.msg import PoseArray, Twist, WrenchStamped
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter as RosParameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Empty, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from duopal_coordination.geometry import mat_to_quat, pose_matrix, tf_matrix
from duopal_coordination.waits import SimWaits
from duopal_interfaces.msg import ArmControllerState, CartesianGoal, PanelMonitorState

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
LEADER, FOLLOWER = 'tiago_1', 'tiago_2'
ROBOTS = (LEADER, FOLLOWER)
Q_CARRY = np.array([0.161, 0.681, -1.435, 1.723, 1.446, 0.278, 0.811])
CARRY_HEIGHT = 0.85
ARM_JOINTS = [f'arm_{i}_joint' for i in range(1, 8)]
EXPECTED_MASS, MASS_TOLERANCE = 0.5, 0.1


def duration(sec):
    return Duration(sec=int(sec), nanosec=int((sec % 1) * 1e9))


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


class DualCarry(SimWaits, Node):
    """Both robots and the panel; grasp() and lift() are the start of every carry."""

    def __init__(self, args, name):
        super().__init__(name, parameter_overrides=[
            RosParameter('use_sim_time', RosParameter.Type.BOOL, True)])
        self.args = args
        self.phase = 'init'
        self.phase_log = []
        self.recording = False
        self.panel = None
        self.monitor = None
        self.break_info = None
        self.abort_on_break = True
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

    def record(self):
        """Hook: metrics of the carry test."""

    def set_reference(self):
        """Hook: ground-truth formation reference of the carry test."""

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

    def stop_all(self):
        self.enable_admittance(False)
        for r in self.robots:
            if CART_CTRL in r.state:
                q = r.state[CART_CTRL].ee_pose_ref.orientation
                self.cart_goal(r, r.ref(), [q.x, q.y, q.z, q.w], 0.05)
