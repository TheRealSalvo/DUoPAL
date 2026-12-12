import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, String


class PanelRelease(Node):
    """Requests detach until the DetachableJoint reports that it has released the panel."""

    def __init__(self):
        super().__init__('panel_release')
        self.released = False
        self.pub = self.create_publisher(Empty, 'panel/detach', 10)
        self.create_subscription(String, 'panel/state', self.on_state, 10)
        self.create_timer(0.01, lambda: self.pub.publish(Empty()))

    def on_state(self, msg):
        self.get_logger().info(f'panel/state: {msg.data}')
        self.released = msg.data == 'detached'


def main():
    rclpy.init()
    node = PanelRelease()
    try:
        while rclpy.ok() and not node.released:
            rclpy.spin_once(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
