"""Common part of the detectors: head pointing, frame collection and the ~/detect service.

The poses are published in <ns>/odom, so they stay valid while the base moves.
The detectors are lifecycle nodes: the camera is subscribed only while active and only for the
frames of a request or while tracking. With the parameter autostart (default) they activate
themselves.
"""
import math
import threading
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, PoseStamped
from rclpy._rclpy_pybind11 import InvalidHandle
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray

from duopal_interfaces.srv import Detect
from duopal_traffic.worlds import world_config

HEAD_JOINTS = ['head_1_joint', 'head_2_joint']
# Head geometry of the robot model: pan axis in torso_lift_link, tilt axis in the pan frame,
# camera height above and left of the tilt axis.
PAN_X = 0.182
TILT_X, TILT_Z = 0.005, 0.098
CAMERA_UP, CAMERA_LEFT = 0.08, 0.022
PAN_LIMIT = 1.2
TILT_LIMITS = (-1.0, 0.7)


def head_angles(target):
    """Pan and tilt that centre a point given in torso_lift_link in the image."""
    x, y, z = target[0] - PAN_X, target[1], target[2]
    reach = math.hypot(x, y)
    pan = math.atan2(y, x) - math.asin(min(1.0, CAMERA_LEFT / max(reach, 1e-3)))
    x, z = reach - TILT_X, z - TILT_Z
    tilt = math.atan2(z, x) - math.asin(min(1.0, CAMERA_UP / max(math.hypot(x, z), 1e-3)))
    return (max(-PAN_LIMIT, min(PAN_LIMIT, pan)),
            max(TILT_LIMITS[0], min(TILT_LIMITS[1], tilt)))


def matrix(t, q):
    x, y, z, w = q.x, q.y, q.z, q.w
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    m[:3, 3] = t.x, t.y, t.z
    return m


def yaw_of(m):
    return math.atan2(m[1, 0], m[0, 0])


def label(header, ns, ident, position, text):
    marker = Marker(header=header, ns=ns, id=ident, type=Marker.TEXT_VIEW_FACING, text=text)
    x, y, z = map(float, position)
    marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = x, y, z
    marker.scale.z = 0.16
    marker.color.r = marker.color.g = marker.color.b = marker.color.a = 1.0
    return marker


def line(header, ns, ident, points, width):
    marker = Marker(header=header, ns=ns, id=ident, type=Marker.LINE_STRIP)
    marker.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in points]
    marker.pose.orientation.w = 1.0
    marker.scale.x = width
    marker.color.g = marker.color.a = 1.0
    return marker


def mean_pose(poses):
    """Median position and mean heading of (x, y, z, yaw) samples."""
    p = np.array(poses)
    yaw = math.atan2(np.sin(p[:, 3]).mean(), np.cos(p[:, 3]).mean())
    return (*np.median(p[:, :3], axis=0), yaw)


class Detector(LifecycleNode):
    """Subclasses give the sensor subscription, the head target and the pose of one frame."""

    def __init__(self, name, topic):
        super().__init__(name, parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.ns = self.get_namespace().strip('/')
        self.config = world_config(self.declare_parameter('world', 'duopal_room.sdf').value)
        self.frames_wanted = self.declare_parameter('frames', 10).value
        self.group = ReentrantCallbackGroup()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.head = {}
        self.camera = None
        # Image of the last detection with its outline [px] and caption, camera position in odom.
        self.view = None
        self.eye = np.zeros(3)
        self.latest = None
        # Frame waiting for the transform of its stamp, and since when (wall time).
        self.pending = None
        self.lock = threading.Lock()
        self.station = None
        self.window = deque(maxlen=self.frames_wanted)
        self.subscriptions_on = []
        self.active = False
        self.autostart = self.declare_parameter('autostart', True).value
        # Test parameter: that many detection requests fail.
        self.failures = self.declare_parameter('fail_requests', 0).value
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pose_pub = self.create_publisher(PoseStamped, f'perception/{topic}', latched)
        self.marker_pub = self.create_publisher(MarkerArray, f'perception/{topic}_markers', latched)
        self.image_pub = self.create_publisher(Image, 'perception/image', latched)
        self.head_pub = self.create_publisher(
            JointTrajectory, 'head_controller/joint_trajectory', 10)
        self.create_subscription(JointState, 'joint_states', self.on_joints, 1,
                                 callback_group=self.group)
        self.create_service(Detect, '~/detect', self.on_detect,
                            callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(0.1, self.track, callback_group=MutuallyExclusiveCallbackGroup())
        self.tracking = False
        self.pointed = 0.0
        # Frames processed and with a detection since the last request.
        self.processed = self.detected = 0

    def on_activate(self, state):
        self.active = True
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state):
        self.active = self.tracking = False
        self.subscribe(False)
        return TransitionCallbackReturn.SUCCESS

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_joints(self, msg):
        for name, position in zip(msg.name, msg.position):
            if name in HEAD_JOINTS:
                self.head[name] = position

    def on_info(self, msg):
        self.camera = np.array(msg.k).reshape(3, 3)

    def publish_image(self):
        if self.view is None:
            return
        image, outline, caption = self.view
        image = np.ascontiguousarray(image)
        pixels = np.round(outline).astype(np.int32)
        cv2.polylines(image, [pixels], True, (0, 255, 0), 3)
        cv2.rectangle(image, (0, 0), (image.shape[1], 34), (0, 0, 0), -1)
        cv2.putText(image, f'{self.ns}: {caption}', (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.65,
                    (0, 255, 0), 2)
        msg = Image(height=image.shape[0], width=image.shape[1], encoding='rgb8',
                    step=3 * image.shape[1], data=image.tobytes())
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f'{self.ns}/head_front_camera_color_optical_frame'
        self.image_pub.publish(msg)

    def on_frame(self, msg):
        self.latest = msg

    def transform(self, target, source, stamp=None):
        time_ = Time() if stamp is None else Time.from_msg(stamp)
        tf = self.buffer.lookup_transform(target, source, time_,
                                          timeout=rclpy.duration.Duration(seconds=1.0))
        return matrix(tf.transform.translation, tf.transform.rotation)

    def station_in_base(self):
        """Expected pose of the station in the base frame, from localization and the map."""
        x, y, yaw = self.config['stations'][self.station]
        station = np.eye(4)
        station[:2, :2] = [[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]]
        station[:2, 3] = x, y
        return np.linalg.inv(self.transform('map', f'{self.ns}/base_footprint')) @ station

    def point_head(self, duration):
        torso = np.linalg.inv(self.transform(f'{self.ns}/base_footprint',
                                             f'{self.ns}/torso_lift_link'))
        target = torso @ np.append(self.head_target(), 1.0)
        angles = head_angles(target)
        point = JointTrajectoryPoint(positions=[float(a) for a in angles], time_from_start=Duration(
            sec=int(duration), nanosec=int(1e9 * (duration % 1.0))))
        self.head_pub.publish(JointTrajectory(joint_names=HEAD_JOINTS, points=[point]))
        self.pointed = self.now()
        return angles

    def subscribe(self, on):
        with self.lock:
            if on and not self.subscriptions_on and self.active:
                self.latest = self.pending = None
                self.subscriptions_on = [
                    self.create_subscription(*self.source, self.on_frame, 1,
                                             callback_group=self.group),
                    self.create_subscription(CameraInfo, 'head_front_camera/camera_info',
                                             self.on_info, 1, callback_group=self.group)]
            elif not on:
                for subscription in self.subscriptions_on:
                    self.destroy_subscription(subscription)
                self.subscriptions_on = []

    def take(self):
        """Measurement of the newest frame, added to the window; False without a new frame."""
        if self.camera is None:
            return False
        with self.lock:
            if self.pending is None and self.latest is not None:
                self.pending, self.latest = (self.latest, time.time()), None
            if self.pending is None:
                return False
            msg, since = self.pending
            # A frame can arrive before the transforms of its instant.
            if (time.time() - since < 2.0 and not self.buffer.can_transform(
                    f'{self.ns}/odom', msg.header.frame_id, Time.from_msg(msg.header.stamp))):
                return False
            self.pending = None
        try:
            found = self.measure(msg)
        except TransformException as e:
            self.problem = str(e)
            return True
        self.processed += 1
        if found is not None:
            self.detected += 1
            self.window.append(found)
        return True

    def estimate(self):
        poses = [f[0] for f in self.window]
        return mean_pose(poses), float(np.median([f[1] for f in self.window]))

    def publish(self):
        (x, y, z, yaw), quality = self.estimate()
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f'{self.ns}/odom'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, (x, y, z))
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pose_pub.publish(msg)
        self.marker_pub.publish(self.markers(msg))
        self.publish_image()
        return msg

    def on_detect(self, request, response):
        self.tracking = False
        if not self.active:
            response.message = 'detector not active'
            return response
        if not request.station:
            self.station = None
            self.subscribe(False)
            response.success = True
            response.message = f'stopped, detected in {self.detected} of {self.processed} frames'
            return response
        if request.station not in self.config['stations']:
            response.message = f'unknown station {request.station}'
            return response
        if self.failures > 0:
            self.failures -= 1
            response.message = 'detection failure injected by fail_requests'
            self.get_logger().warning(response.message)
            return response
        start, wall = self.now(), time.time()
        self.station = request.station
        self.window.clear()
        self.processed = self.detected = 0
        self.problem = 'no frame from the camera'
        try:
            wanted = self.point_head(1.5)
            while self.now() - start < 6.0 and time.time() - wall < 60.0:
                if self.now() - start > 1.8 and len(self.head) == 2 and all(
                        abs(self.head[j] - a) < 0.02 for j, a in zip(HEAD_JOINTS, wanted)):
                    break
                time.sleep(0.02)
            settled = self.now() + 0.3
            while self.now() < settled and time.time() - wall < 60.0:
                time.sleep(0.01)
            self.subscribe(True)
            seen, frames_wall = 0, time.time()
            while len(self.window) < self.frames_wanted and seen < 3 * self.frames_wanted \
                    and time.time() - frames_wall < 90.0:
                seen += self.take()
                time.sleep(0.01)
        except TransformException as e:
            self.problem = str(e)
        response.duration = self.now() - start
        response.frames = len(self.window)
        if self.window:
            response.pose = self.publish()
            response.quality = self.estimate()[1]
        response.success = len(self.window) >= self.frames_wanted // 2
        response.message = self.describe() if response.success else self.problem
        self.tracking = request.track
        if not request.track:
            self.subscribe(False)
        self.get_logger().info(f'{self.station}: {response.message} '
                               f'({response.frames} frames, {response.duration:.1f} s)')
        return response

    def track(self):
        if not self.tracking or self.station is None:
            return
        if self.now() - self.pointed > 0.5:
            try:
                self.point_head(0.5)
            except TransformException:
                return
        self.subscribe(True)
        before = self.window[-1] if self.window else None
        if self.take() and self.window and self.window[-1] is not before:
            self.publish()


def run(node_class):
    rclpy.init()
    node = node_class()
    if node.autostart:
        node.trigger_configure()
        node.trigger_activate()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        while rclpy.ok():
            try:
                executor.spin_once()
            except InvalidHandle:
                # A frame arrived while its subscription was being destroyed; the callback group
                # is reentrant, so the dropped callback holds nothing.
                pass
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
