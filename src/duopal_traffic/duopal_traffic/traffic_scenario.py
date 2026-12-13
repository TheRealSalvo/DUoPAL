"""Sends the two robots of a demo their goals at the same time, once both Nav2 stacks are up."""
import math

import rclpy
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter

from duopal_traffic.worlds import world_config


class Scenario(Node):
    def __init__(self):
        super().__init__('traffic_scenario', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        goals = world_config(self.declare_parameter('world', 'traffic_crossing').value)['goals']
        self.settle = self.declare_parameter('settle_s', 5.0).value
        self.pending = {ns: (goal, ActionClient(self, NavigateToPose, f'/{ns}/navigate_to_pose'))
                        for ns, goal in goals.items()}
        self.ready_since = None
        self.create_timer(0.5, self.tick)

    def tick(self):
        if not self.pending:
            return
        if not all(client.server_is_ready() for _, client in self.pending.values()):
            self.ready_since = None
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        self.ready_since = self.ready_since or now
        if now - self.ready_since < self.settle:
            return
        for ns, ((x, y, yaw), client) in list(self.pending.items()):
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
            goal.pose.pose.orientation.z = math.sin(yaw / 2)
            goal.pose.pose.orientation.w = math.cos(yaw / 2)
            client.send_goal_async(goal).add_done_callback(
                lambda future, ns=ns, item=self.pending.pop(ns): self.answered(future, ns, item))

    def answered(self, future, ns, item):
        if future.result().accepted:
            self.get_logger().info(f'{ns}: goal {item[0]} accepted')
        else:
            # Nav2 rejects goals until its lifecycle nodes are active.
            self.pending[ns] = item


def main():
    rclpy.init()
    node = Scenario()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
