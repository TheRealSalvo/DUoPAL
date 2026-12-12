"""RViz interactive marker for one arm: drag to send a Cartesian goal, right-click for the menu."""
import argparse
import math

import rclpy
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ListControllers, SwitchController
from duopal_interfaces.msg import CartesianGoal
from geometry_msgs.msg import Pose
from interactive_markers import InteractiveMarkerServer, MenuHandler
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import (InteractiveMarker, InteractiveMarkerControl,
                                    InteractiveMarkerFeedback, Marker)

JOINT_CTRL = 'arm_joint_impedance_controller'
CART_CTRL = 'arm_cartesian_impedance_controller'
ROOT = 'torso_lift_link'
TIP = 'gripper_grasping_frame'
POSES = {'ready': [0.3, 0.2, -1.0, 1.2, 0.0, 0.6, 0.0],
         'carry': [0.161, 0.681, -1.435, 1.723, 1.446, 0.278, 0.811]}
JOINT_MOVE_S = 6.0
MIN_GOAL_S = 1.5
SETTLE_S = 2.0
LINEAR_SPEED, ANGULAR_SPEED = 0.1, 0.5
REACH = 0.9
FINGER_OPEN, FINGER_CLOSE = 0.04, 0.0
TORSO_HEIGHTS = (0.0, 0.15, 0.35)
TORSO_JOINT = 'torso_lift_joint'
TORSO_MIN_S, TORSO_SPEED = 2.0, 0.065


def duration(sec):
    return Duration(sec=int(sec), nanosec=int((sec % 1) * 1e9))


class ArmMarker(Node):
    def __init__(self, ns):
        super().__init__('arm_marker', namespace=ns, parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.name = f'{ns}_arm'
        self.frame = f'{ns}/{ROOT}'
        self.tip = f'{ns}/{TIP}'
        self.active = None
        self.dragging = False
        self.placed = False
        self.snap_timer = None
        self.torso_height = None
        self.create_subscription(JointState, 'joint_states', self.on_joints, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cart_pub = self.create_publisher(CartesianGoal, f'{CART_CTRL}/cartesian_goal', 10)
        self.joint_pub = self.create_publisher(JointTrajectoryPoint, f'{JOINT_CTRL}/joint_goal', 10)
        self.gripper_pub = self.create_publisher(
            JointTrajectory, 'gripper_controller/joint_trajectory', 10)
        self.torso_pub = self.create_publisher(
            JointTrajectory, 'torso_controller/joint_trajectory', 10)
        self.list_cli = self.create_client(ListControllers, 'controller_manager/list_controllers')
        self.switch_cli = self.create_client(SwitchController,
                                             'controller_manager/switch_controller')
        self.server = InteractiveMarkerServer(self, 'arm_marker')
        self.menu = MenuHandler()
        for title, action in (
                ('Cartesian mode', lambda: self.set_mode(CART_CTRL)),
                ('Joint mode', lambda: self.set_mode(JOINT_CTRL)),
                ('Go to ready pose', lambda: self.go_to('ready')),
                ('Go to carry pose', lambda: self.go_to('carry')),
                ('Open gripper', lambda: self.gripper(FINGER_OPEN)),
                ('Close gripper', lambda: self.gripper(FINGER_CLOSE)),
                ('Reset marker', self.snap)):
            self.menu.insert(title, callback=lambda feedback, run=action: run())
        torso = self.menu.insert('Torso')
        for height in TORSO_HEIGHTS:
            self.menu.insert(f'{height:g} m', parent=torso,
                             callback=lambda feedback, h=height: self.torso(h))
        self.server.insert(self.make_marker(), feedback_callback=self.on_feedback)
        self.menu.apply(self.server, self.name)
        self.server.applyChanges()
        self.create_timer(0.5, self.poll)

    def make_marker(self):
        marker = InteractiveMarker(name=self.name, scale=0.25)
        marker.header.frame_id = self.frame
        marker.description = f'{self.get_namespace().strip("/")} arm'
        box = Marker(type=Marker.CUBE)
        box.scale.x = box.scale.y = box.scale.z = 0.05
        box.color.r, box.color.g, box.color.b, box.color.a = 1.0, 0.6, 0.0, 0.7
        center = InteractiveMarkerControl(
            name='move_3d', interaction_mode=InteractiveMarkerControl.MOVE_3D,
            always_visible=True, markers=[box])
        marker.controls.append(center)
        half = math.sqrt(0.5)
        for axis, (x, y, z) in (('x', (half, 0.0, 0.0)), ('y', (0.0, 0.0, half)),
                                ('z', (0.0, half, 0.0))):
            for kind, mode in (('move', InteractiveMarkerControl.MOVE_AXIS),
                               ('rotate', InteractiveMarkerControl.ROTATE_AXIS)):
                control = InteractiveMarkerControl(name=f'{kind}_{axis}', interaction_mode=mode)
                control.orientation.w, control.orientation.x = half, x
                control.orientation.y, control.orientation.z = y, z
                marker.controls.append(control)
        return marker

    def ee_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.frame, self.tip, Time()).transform
        except TransformException:
            return None
        pose = Pose(orientation=t.rotation)
        pose.position.x, pose.position.y, pose.position.z = (
            t.translation.x, t.translation.y, t.translation.z)
        return pose

    def snap(self):
        if self.snap_timer is not None:
            self.destroy_timer(self.snap_timer)
            self.snap_timer = None
        pose = self.ee_pose()
        if pose is None:
            return
        self.server.setPose(self.name, pose, Header(frame_id=self.frame))
        self.server.applyChanges()
        self.placed = True

    def snap_after(self, seconds):
        if self.snap_timer is not None:
            self.destroy_timer(self.snap_timer)
        self.snap_timer = self.create_timer(seconds + 0.5, self.snap)

    def poll(self):
        if not self.placed and self.active and self.snap_timer is None:
            self.snap_after(SETTLE_S)
        if self.list_cli.service_is_ready():
            self.list_cli.call_async(ListControllers.Request()).add_done_callback(self.on_list)

    def on_list(self, future):
        self.active = next((c.name for c in future.result().controller
                            if c.name in (JOINT_CTRL, CART_CTRL) and c.state == 'active'), None)

    def set_mode(self, controller, then=None):
        if self.active == controller:
            if then:
                then()
            return
        other = CART_CTRL if controller == JOINT_CTRL else JOINT_CTRL
        request = SwitchController.Request(
            activate_controllers=[controller], deactivate_controllers=[other],
            strictness=SwitchController.Request.STRICT)

        def done(future):
            if not future.result().ok:
                self.get_logger().error(f'switch to {controller} failed')
                return
            self.active = controller
            self.get_logger().info(f'{controller} active')
            self.snap()
            if then:
                then()

        self.switch_cli.call_async(request).add_done_callback(done)

    def go_to(self, name):
        def send():
            self.joint_pub.publish(JointTrajectoryPoint(
                positions=POSES[name], time_from_start=duration(JOINT_MOVE_S)))
            self.get_logger().info(f'going to the {name} pose')
            self.snap_after(JOINT_MOVE_S)

        self.set_mode(JOINT_CTRL, then=send)

    def gripper(self, position):
        point = JointTrajectoryPoint(positions=[position, position],
                                     time_from_start=duration(1.5))
        self.gripper_pub.publish(JointTrajectory(
            joint_names=['gripper_right_finger_joint', 'gripper_left_finger_joint'],
            points=[point]))
        self.get_logger().info(f'gripper to {position}')

    def on_joints(self, msg):
        if TORSO_JOINT in msg.name:
            self.torso_height = msg.position[msg.name.index(TORSO_JOINT)]

    def torso(self, height):
        if self.torso_height is None:
            self.get_logger().warn('torso height unknown, ignored')
            return
        seconds = max(TORSO_MIN_S, abs(height - self.torso_height) / TORSO_SPEED)
        point = JointTrajectoryPoint(positions=[height], time_from_start=duration(seconds))
        self.torso_pub.publish(JointTrajectory(joint_names=[TORSO_JOINT], points=[point]))
        self.get_logger().info(f'torso to {height} m in {seconds:.1f} s')
        self.snap_after(seconds)

    def on_feedback(self, feedback):
        if feedback.event_type == InteractiveMarkerFeedback.MOUSE_DOWN:
            self.dragging = True
        elif feedback.event_type == InteractiveMarkerFeedback.MOUSE_UP:
            self.dragging = False
            self.send_goal(feedback.pose)

    def send_goal(self, pose):
        current = self.ee_pose()
        if current is None:
            return
        if self.active != CART_CTRL:
            self.get_logger().warn('goal refused: choose "Cartesian mode" in the menu first')
            self.snap()
            return
        p, o = pose.position, pose.orientation
        radius = math.sqrt(p.x**2 + p.y**2 + p.z**2)
        if radius > REACH:
            p.x, p.y, p.z = (v * REACH / radius for v in (p.x, p.y, p.z))
            self.get_logger().warn(f'goal {radius:.2f} m from {ROOT}, clamped to {REACH} m')
        c, q = current.position, current.orientation
        distance = math.dist((p.x, p.y, p.z), (c.x, c.y, c.z))
        dot = abs(o.x * q.x + o.y * q.y + o.z * q.z + o.w * q.w)
        angle = 2.0 * math.acos(min(1.0, dot))
        if distance < 0.002 and angle < 0.02:
            return
        seconds = max(MIN_GOAL_S, distance / LINEAR_SPEED, angle / ANGULAR_SPEED)
        goal = CartesianGoal(duration=duration(seconds))
        goal.pose.header.frame_id = ROOT
        goal.pose.pose = pose
        self.cart_pub.publish(goal)
        self.get_logger().info(
            f'goal ({p.x:.3f}, {p.y:.3f}, {p.z:.3f}), {distance:.3f} m, {seconds:.1f} s')
        self.snap_after(seconds)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--ns', default='tiago_1')
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    rclpy.init()
    node = ArmMarker(args.ns)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.server.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()
