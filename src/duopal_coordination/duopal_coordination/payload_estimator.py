import json
from collections import deque

import numpy as np
import rclpy
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import WrenchStamped
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

ARM_CONTROLLERS = ('arm_joint_impedance_controller', 'arm_cartesian_impedance_controller')
G = 9.81


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def point_mass(force, torque):
    """Mass and lever arm of a hanging load, from force and torque in a frame with z up.

    Only the component of the lever arm perpendicular to the force is observable; the parallel
    component is taken as zero, i.e. the centre of mass is at the height of the sensor.
    """
    mass = abs(force[2]) / G
    arm = np.cross(force, torque) / np.dot(force, force)
    return mass, arm


class PayloadEstimator(Node):
    def __init__(self):
        super().__init__('payload_estimator')
        ns = self.get_namespace().strip('/')
        prefix = f'{ns}/' if ns else ''
        self.window = self.declare_parameter('window_s', 1.0).value
        self.min_force = self.declare_parameter('min_force', 0.5).value
        self.root = prefix + self.declare_parameter('chain_root', 'torso_lift_link').value
        self.tip = prefix + self.declare_parameter('chain_tip', 'gripper_grasping_frame').value
        self.samples = deque()
        self.sensor = None
        self.estimate = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(WrenchStamped, 'ft/wrench_compensated', self.on_wrench, 100)
        group = ReentrantCallbackGroup()
        self.list_cli = self.create_client(ListControllers, 'controller_manager/list_controllers',
                                           callback_group=group)
        self.param_cli = {c: self.create_client(SetParameters, f'{c}/set_parameters',
                                                callback_group=group)
                          for c in ARM_CONTROLLERS}
        self.create_service(Trigger, '~/estimate', self.on_estimate)
        self.create_service(Trigger, '~/apply', self.on_apply)
        self.create_service(Trigger, '~/clear', self.on_clear)

    def on_wrench(self, msg):
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        f, m = msg.wrench.force, msg.wrench.torque
        self.sensor = msg.header.frame_id
        self.samples.append((t, f.x, f.y, f.z, m.x, m.y, m.z))
        while self.samples[0][0] < t - self.window:
            self.samples.popleft()

    def transform(self, source):
        tf = self.tf_buffer.lookup_transform(self.root, source, Time()).transform
        t = tf.translation
        return rotation(tf.rotation), np.array([t.x, t.y, t.z])

    def on_estimate(self, request, response):
        if not self.samples:
            response.message = 'no wrench received'
            return response
        try:
            r_sensor, p_sensor = self.transform(self.sensor)
            r_tip, p_tip = self.transform(self.tip)
        except TransformException as e:
            response.message = str(e)
            return response
        mean = np.mean(self.samples, axis=0)[1:]
        force, torque = r_sensor @ mean[:3], r_sensor @ mean[3:]
        if abs(force[2]) < self.min_force:
            response.message = f'vertical force {force[2]:.3f} N below {self.min_force} N'
            return response
        mass, arm = point_mass(force, torque)
        com = r_tip.T @ (p_sensor + arm - p_tip)
        self.estimate = (float(mass), [float(v) for v in com])
        response.success = True
        response.message = json.dumps({
            'mass': round(self.estimate[0], 4), 'com_tip': np.round(com, 4).tolist(),
            'force_root': np.round(force, 3).tolist(), 'torque_root': np.round(torque, 3).tolist(),
            'lever_arm_root': np.round(arm, 4).tolist(), 'samples': len(self.samples)})
        return response

    async def controllers(self, active_only):
        if not self.list_cli.service_is_ready():
            return []
        result = await self.list_cli.call_async(ListControllers.Request())
        return [c.name for c in result.controller
                if c.name in ARM_CONTROLLERS and (c.state == 'active' or not active_only)
                and c.state in ('active', 'inactive')]

    async def set_payload(self, response, mass, com, active_only):
        names = await self.controllers(active_only)
        if not names:
            response.message = 'no arm impedance controller available'
            return response
        request = SetParameters.Request(parameters=[
            Parameter(name='payload_mass', value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=mass)),
            Parameter(name='payload_com', value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE_ARRAY, double_array_value=com))])
        failed = []
        for name in names:
            result = await self.param_cli[name].call_async(request)
            failed += [f'{name}: {r.reason}' for r in result.results if not r.successful]
        response.success = not failed
        response.message = '; '.join(failed) or (
            f'payload_mass {mass:.4f}, payload_com {[round(v, 4) for v in com]} '
            f'on {", ".join(names)}')
        return response

    async def on_apply(self, request, response):
        if self.estimate is None:
            response.message = 'no estimate available'
            return response
        return await self.set_payload(response, *self.estimate, active_only=True)

    async def on_clear(self, request, response):
        return await self.set_payload(response, 0.0, [0.0, 0.0, 0.0], active_only=False)


def main():
    rclpy.init()
    node = PayloadEstimator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
