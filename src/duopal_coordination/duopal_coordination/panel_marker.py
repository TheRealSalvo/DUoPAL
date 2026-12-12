import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.node import Node
from visualization_msgs.msg import Marker

SIZE = (1.0, 0.4, 0.01)


class PanelMarker(Node):
    def __init__(self):
        super().__init__('panel_marker')
        self.marker = Marker(type=Marker.CUBE, action=Marker.ADD, ns='glass_panel')
        self.marker.header.frame_id = 'world'
        self.marker.scale.x, self.marker.scale.y, self.marker.scale.z = SIZE
        color = self.marker.color
        color.r, color.g, color.b, color.a = 0.6, 0.8, 1.0, 0.5
        self.pub = self.create_publisher(Marker, '/glass_panel/marker', 10)
        self.create_subscription(PoseArray, '/glass_panel/pose', self.on_pose, 10)

    def on_pose(self, msg):
        self.marker.pose = msg.poses[0]
        self.pub.publish(self.marker)


def main():
    rclpy.init()
    node = PanelMarker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
