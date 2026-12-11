import math

import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.node import Node
from std_srvs.srv import Trigger


def _fields(w):
    return [w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z]


def _wrench(values, header):
    msg = WrenchStamped()
    msg.header = header
    msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = values[:3]
    msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = values[3:]
    return msg


class FtProcessor(Node):
    def __init__(self):
        super().__init__('ft_processor')
        self.cutoff = self.declare_parameter('cutoff_hz', 10.0).value
        self.filtered = None
        self.bias = [0.0] * 6
        self.last_t = None
        self.pub_f = self.create_publisher(WrenchStamped, 'ft/wrench_filtered', 10)
        self.pub_c = self.create_publisher(WrenchStamped, 'ft/wrench_compensated', 10)
        self.create_subscription(WrenchStamped, 'ft_sensor_controller/wrench', self.on_wrench, 50)
        self.create_service(Trigger, '~/zero', self.on_zero)

    def on_wrench(self, msg):
        raw = _fields(msg.wrench)
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        if self.filtered is None:
            self.filtered = raw
        else:
            dt = max(t - self.last_t, 0.0)
            tau = 1.0 / (2.0 * math.pi * self.cutoff)
            a = dt / (tau + dt)
            self.filtered = [f + a * (r - f) for f, r in zip(self.filtered, raw)]
        self.last_t = t
        self.pub_f.publish(_wrench(self.filtered, msg.header))
        self.pub_c.publish(_wrench([f - b for f, b in zip(self.filtered, self.bias)], msg.header))

    def on_zero(self, request, response):
        if self.filtered is None:
            response.success = False
            response.message = 'no wrench received yet'
            return response
        self.bias = list(self.filtered)
        response.success = True
        response.message = 'bias ' + ' '.join(f'{b:.4f}' for b in self.bias)
        return response


def main():
    rclpy.init()
    node = FtProcessor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
