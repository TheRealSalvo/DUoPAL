"""Watches the carried panel: internal force along its long axis and its tilt.

F_int = (F_leader - F_follower) . a / 2, where F_i is the force the panel exerts on gripper i
(compensated wrist F/T, expressed in world) and a is the panel long axis pointing from the leader's
end to the follower's end. Positive F_int stretches the panel, negative squeezes it.
"""
import math

import numpy as np
import rclpy
from duopal_interfaces.msg import PanelMonitorState
from geometry_msgs.msg import PoseArray, WrenchStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

from duopal_coordination.geometry import pose_matrix, roll_pitch_yaw, tf_matrix

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class FragilityMonitor(Node):
    def __init__(self):
        super().__init__('fragility_monitor', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.names = [self.declare_parameter('leader', 'tiago_1').value,
                      self.declare_parameter('follower', 'tiago_2').value]
        self.declare_parameter('max_f_int', 15.0)
        self.declare_parameter('max_tilt_deg', 5.0)
        self.wrench = {}
        self.panel = None
        self.armed = False
        self.broken = False
        self.reason = ''
        self.peak_f = self.peak_tilt = 0.0
        self.ticks = 0
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        for ns in self.names:
            self.create_subscription(WrenchStamped, f'/{ns}/ft/wrench_compensated',
                                     lambda m, ns=ns: self.wrench.__setitem__(ns, m), 1)
        self.create_subscription(PoseArray, '/glass_panel/pose',
                                 lambda m: setattr(self, 'panel', pose_matrix(m.poses[0])), 1)
        self.state_pub = self.create_publisher(PanelMonitorState, '/panel_monitor/state', 10)
        self.broken_pub = self.create_publisher(Bool, '/panel_monitor/broken', LATCHED)
        self.reason_pub = self.create_publisher(String, '/panel_monitor/reason', LATCHED)
        self.marker_pub = self.create_publisher(Marker, '/panel_monitor/marker', 10)
        self.create_service(Trigger, '~/arm', self.on_arm)
        self.create_service(Trigger, '~/disarm', self.on_disarm)
        self.broken_pub.publish(Bool(data=False))
        self.reason_pub.publish(String())
        self.create_timer(0.01, self.tick)

    def on_arm(self, request, response):
        self.armed, self.broken, self.reason = True, False, ''
        self.peak_f = self.peak_tilt = 0.0
        self.broken_pub.publish(Bool(data=False))
        self.reason_pub.publish(String())
        response.success = True
        response.message = 'armed'
        return response

    def on_disarm(self, request, response):
        self.armed = False
        response.success = True
        response.message = (f'disarmed, peak F_int {self.peak_f:.2f} N, '
                            f'peak tilt {math.degrees(self.peak_tilt):.2f} deg')
        return response

    def forces(self):
        """Force on each gripper and gripper position, in world."""
        forces, points = [], []
        for ns in self.names:
            msg = self.wrench[ns]
            t = tf_matrix(self.tf_buffer.lookup_transform('world', msg.header.frame_id, Time()))
            f = msg.wrench.force
            forces.append(t[:3, :3] @ np.array([f.x, f.y, f.z]))
            points.append(t[:3, 3])
        return forces, points

    def tick(self):
        if self.panel is None or len(self.wrench) < 2:
            return
        try:
            forces, points = self.forces()
        except TransformException:
            return
        axis = self.panel[:3, 0]
        if np.dot(points[1] - points[0], axis) < 0.0:
            axis = -axis
        f_int = float(np.dot(forces[0] - forces[1], axis)) / 2.0
        roll, pitch, _ = roll_pitch_yaw(self.panel)
        tilt = max(abs(roll), abs(pitch))
        max_f = self.get_parameter('max_f_int').value
        max_tilt = math.radians(self.get_parameter('max_tilt_deg').value)
        stamp = self.get_clock().now()
        if self.armed:
            self.peak_f = max(self.peak_f, abs(f_int))
            self.peak_tilt = max(self.peak_tilt, tilt)
            reasons = []
            if abs(f_int) > max_f:
                reasons.append(f'F_int {f_int:.2f} N above {max_f} N')
            if tilt > max_tilt:
                reasons.append(f'tilt {math.degrees(tilt):.2f} deg above '
                               f'{math.degrees(max_tilt):.1f} deg')
            if reasons and not self.broken:
                self.broken, self.reason = True, ', '.join(reasons)
                self.broken_pub.publish(Bool(data=True))
                self.reason_pub.publish(String(data=self.reason))
                self.get_logger().error(
                    f'panel broken at {stamp.nanoseconds * 1e-9:.3f} s: {self.reason}')
        msg = PanelMonitorState(
            f_int=f_int, tilt=tilt, peak_f_int=self.peak_f, peak_tilt=self.peak_tilt,
            margin_f_int=max_f - abs(f_int), margin_tilt=max_tilt - tilt,
            armed=self.armed, broken=self.broken, reason=self.reason)
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = 'world'
        self.state_pub.publish(msg)
        self.ticks += 1
        if self.ticks % 10 == 0:
            self.publish_marker(msg)

    def publish_marker(self, state):
        m = Marker(ns='panel_monitor', type=Marker.TEXT_VIEW_FACING)
        m.header.frame_id = 'world'
        m.pose.position.x, m.pose.position.y = self.panel[0, 3], self.panel[1, 3]
        m.pose.position.z = self.panel[2, 3] + 0.4
        m.scale.z = 0.1
        m.color.a = 1.0
        m.color.r, m.color.g = (1.0, 0.0) if state.broken else (0.0, 0.8 if state.armed else 0.4)
        m.text = (f'F_int {state.f_int:+.1f} N  tilt {math.degrees(state.tilt):.1f} deg'
                  + ('  BROKEN' if state.broken else '' if state.armed else '  (not armed)'))
        self.marker_pub.publish(m)


def main():
    rclpy.init()
    node = FragilityMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
