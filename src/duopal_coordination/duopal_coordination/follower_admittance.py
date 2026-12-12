"""Base velocity of the follower from the wrench on its wrist: v = k * deadband(filtered F)."""
import math
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Twist, WrenchStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from duopal_coordination.geometry import tf_matrix

DEFAULTS = {'gain_x': 0.03, 'gain_y': 0.15, 'gain_angular': 0.6, 'deadband_force': 0.5,
            'deadband_torque': 0.1, 'filter_tau': 0.1, 'max_linear': 0.3, 'max_angular': 0.5}


def deadband(value, width):
    return math.copysign(max(abs(value) - width, 0.0), value)


class FollowerAdmittance(Node):
    def __init__(self):
        super().__init__('follower_admittance', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        for name, value in DEFAULTS.items():
            self.declare_parameter(name, value)
        self.base = self.get_namespace().strip('/') + '/base_footprint'
        self.enabled = False
        self.wrench = None
        self.samples = deque(maxlen=50)
        self.offset = np.zeros(3)
        self.filtered = np.zeros(3)
        self.last_t = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(Twist, 'coop/cmd_vel', 10)
        self.input_pub = self.create_publisher(WrenchStamped, '~/input', 10)
        self.create_subscription(WrenchStamped, 'ft/wrench_compensated',
                                 lambda m: setattr(self, 'wrench', m), 1)
        self.create_service(Trigger, '~/zero', self.on_zero)
        self.create_service(SetBool, '~/enable', self.on_enable)
        self.create_timer(0.01, self.tick)

    def planar(self):
        """(fx, fy, tz) in the base frame."""
        t = tf_matrix(self.tf_buffer.lookup_transform(self.base, self.wrench.header.frame_id, Time()))
        f, m = self.wrench.wrench.force, self.wrench.wrench.torque
        force = t[:3, :3] @ np.array([f.x, f.y, f.z])
        torque = t[:3, :3] @ np.array([m.x, m.y, m.z])
        return np.array([force[0], force[1], torque[2]])

    def on_zero(self, request, response):
        if len(self.samples) < self.samples.maxlen:
            response.message = 'not enough wrench samples yet'
            return response
        self.offset = np.mean(self.samples, axis=0)
        self.filtered = np.zeros(3)
        response.success = True
        response.message = 'offset fx %.3f N, fy %.3f N, tz %.3f Nm' % tuple(self.offset)
        return response

    def on_enable(self, request, response):
        self.enabled = request.data
        self.filtered = np.zeros(3)
        if not self.enabled:
            self.pub.publish(Twist())
        response.success = True
        response.message = 'enabled' if self.enabled else 'disabled'
        return response

    def tick(self):
        if self.wrench is None:
            return
        try:
            value = self.planar()
        except TransformException:
            return
        self.samples.append(value)
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.0 if self.last_t is None else max(now - self.last_t, 0.0)
        self.last_t = now
        p = {name: self.get_parameter(name).value for name in DEFAULTS}
        self.filtered += dt / (p['filter_tau'] + dt) * (value - self.offset - self.filtered)
        msg = WrenchStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base
        msg.wrench.force.x, msg.wrench.force.y, msg.wrench.torque.z = map(float, self.filtered)
        self.input_pub.publish(msg)
        if not self.enabled:
            return
        limit = lambda v, m: max(-m, min(m, v))
        cmd = Twist()
        cmd.linear.x, cmd.linear.y = (
            limit(p[gain] * deadband(float(f), p['deadband_force']), p['max_linear'])
            for gain, f in zip(('gain_x', 'gain_y'), self.filtered[:2]))
        cmd.angular.z = limit(
            p['gain_angular'] * deadband(float(self.filtered[2]), p['deadband_torque']),
            p['max_angular'])
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = FollowerAdmittance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
