"""What the action servers share: the goal execution with cancel and safe stop, the detectors with
their evaluation against ground truth, and straight base motions on the cooperative command topic."""
import json
import math
import threading
import time
import traceback

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from tf2_ros import TransformException

from duopal_coordination.dual_carry_test import Broken
from duopal_coordination.geometry import pose_matrix, roll_pitch_yaw, transform, wrap
from duopal_coordination.stations import compose, slot_pose
from duopal_coordination.waits import Deadline
from duopal_interfaces.srv import Detect

DRIVE_SPEED = 0.1
CORRECTION_SPEED, CORRECTION_TURN = 0.05, 0.1
CORRECTION_GOAL = (0.01, math.radians(0.5))


class Cancelled(Exception):
    pass


def clip(value, limit):
    return max(-limit, min(limit, value))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def planar(pose):
    return (pose.position.x, pose.position.y, yaw_of(pose.orientation))


def error_to(pose, target):
    """(dx, dy, dyaw) of target in the frame of pose; both (x, y, yaw)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = target[0] - pose[0], target[1] - pose[1]
    return c * dx + s * dy, -s * dx + c * dy, wrap(target[2] - pose[2])


def pose_error(found, true, symmetric=False):
    """Position and heading error of two (x, y, yaw); symmetric: heading modulo 180 deg."""
    yaw = wrap(found[2] - true[2])
    if symmetric and abs(yaw) > math.pi / 2:
        yaw = wrap(yaw + math.pi)
    return {'position_cm': round(100 * math.hypot(found[0] - true[0], found[1] - true[1]), 2),
            'yaw_deg': round(math.degrees(yaw), 2)}


def goal_pose(x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.x, pose.pose.position.y = float(x), float(y)
    pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return pose


class Mission:
    """Mixin of a node that serves mission actions, one goal at a time.

    The node provides now(), log(), call(), config, robots (with ns, coop_pub and base) and
    safe_stop(); init_mission() is called once at the end of its constructor.
    """

    def init_mission(self):
        self.goal = None
        self.busy = threading.Lock()
        self.action_group = ReentrantCallbackGroup()
        self.odom = {}
        self.seen_panel = {}
        self.seen_station = {}
        self.detectors = {}
        for robot in self.robots:
            ns = robot.ns
            self.create_subscription(
                Odometry, f'/{ns}/mobile_base_controller/odometry',
                lambda m, ns=ns: self.odom.__setitem__(ns, m.pose.pose), 1)
            self.detectors[ns] = {
                what: self.create_client(Detect, f'/{ns}/{node}/detect') for what, node in
                (('panel', 'panel_detector'), ('station', 'station_marker_detector'))}
            self.create_subscription(PoseStamped, f'/{ns}/perception/station',
                                     lambda m, ns=ns: self.on_station(ns, m), 1)

    # Goals

    def serve(self, action_type, name, execute):
        return ActionServer(
            self, action_type, name, lambda handle: self.run_goal(action_type, handle, execute),
            goal_callback=lambda goal: GoalResponse.REJECT if self.busy.locked()
            else GoalResponse.ACCEPT,
            cancel_callback=lambda handle: CancelResponse.ACCEPT,
            callback_group=self.action_group)

    def run_goal(self, action_type, handle, execute):
        result = action_type.Result()
        report = {}
        with self.busy:
            self.goal = handle
            try:
                execute(handle.request, result, report)
                result.success = True
                handle.succeed()
            except Cancelled:
                self.stop_goal()
                reason = self.broken_reason()
                result.message = f'panel broken ({reason})' if reason else 'cancelled'
                handle.canceled()
            except Broken as e:
                self.stop_goal()
                result.message = f'panel broken ({e})'
                handle.abort()
            except (RuntimeError, TransformException) as e:
                self.stop_goal()
                result.message = str(e)
                handle.abort()
            except Exception as e:
                report['traceback'] = traceback.format_exc()
                self.get_logger().error(report['traceback'])
                self.stop_goal()
                result.message = f'{type(e).__name__}: {e}'
                handle.abort()
            self.finish_report(report)
            result.report = json.dumps(report)
            self.log(f'result: success {result.success}, {result.message}')
            self.goal = None
        return result

    def finish_report(self, report):
        """Last values of a step's report, after its safe stop if there was one."""

    def stop_goal(self):
        # The waits of the stop itself must not raise again.
        self.goal = None
        try:
            self.safe_stop()
        except Exception as e:
            self.get_logger().error(f'safe stop: {type(e).__name__}: {e}')

    def broken_reason(self):
        """Why the panel broke, if the server has seen it break."""
        info = getattr(self, 'break_info', None)
        return info['reason'] if info else ''

    def feedback(self, action_type, **values):
        if self.goal is not None:
            self.goal.publish_feedback(action_type.Feedback(**values))

    def check_cancel(self):
        if self.goal is not None and self.goal.is_cancel_requested:
            raise Cancelled()

    def wait_future(self, future, timeout, what):
        self.wait_for(future.done, timeout, what)
        return future.result()

    # Perception

    def on_station(self, ns, msg):
        self.seen_station[ns] = (planar(msg.pose), self.now())

    def odom_matrix(self, ns):
        return pose_matrix(self.odom[ns])

    def detect(self, what, station, robots, track=False, required=True):
        """Calls the detectors of the robots together; results by robot, with their true error."""
        request = Detect.Request(station=station, track=track)
        futures = {}
        for r in robots:
            client = self.detectors[r.ns][what]
            self.wait_for(client.service_is_ready, 30.0, f'{r.ns} {what} detector')
            futures[r.ns] = client.call_async(request)
        self.wait_for(lambda: all(f.done() for f in futures.values()), 300.0, f'{what} detection')
        out = {}
        for r in robots:
            res = futures[r.ns].result()
            entry = out[r.ns] = {'found': res.success, 'message': res.message,
                                 'frames': res.frames, 'time_s': round(res.duration, 2),
                                 'quality': round(res.quality, 4)}
            if not res.success:
                if required:
                    raise RuntimeError(f'{r.ns}: {what} detection failed: {res.message}')
                continue
            if not station:
                continue
            if what == 'panel':
                self.seen_panel[r.ns] = pose_matrix(res.pose.pose)
            else:
                self.seen_station[r.ns] = (planar(res.pose.pose), self.now())
            entry['error_true'] = self.perception_error(what, station, r)
        self.log(f'{what} {station}: {json.dumps(out)}')
        return out

    def in_world(self, robot, m):
        """A pose of the robot's odom frame in the world, for the evaluation."""
        return robot.base @ np.linalg.inv(self.odom_matrix(robot.ns)) @ m

    def perception_error(self, what, station, robot):
        if robot.base is None:
            return None
        if what == 'panel':
            if self.panel is None:
                return None
            m = self.in_world(robot, self.seen_panel[robot.ns])
            true = (self.panel[0, 3], self.panel[1, 3], roll_pitch_yaw(self.panel)[2])
            out = pose_error((m[0, 3], m[1, 3], roll_pitch_yaw(m)[2]), true, symmetric=True)
            out['height_cm'] = round(100 * float(m[2, 3] - self.panel[2, 3]), 2)
            return out
        (x, y, yaw), _ = self.seen_station[robot.ns]
        m = self.in_world(robot, transform((x, y, 0.0), (0, 0, math.sin(yaw / 2), math.cos(yaw / 2))))
        true = self.config['stations'][station]
        seen = (m[0, 3], m[1, 3], roll_pitch_yaw(m)[2])
        out = pose_error(seen, true)
        # Effect of both errors at the robot's slot, where the pose is used.
        out['at_slot_cm'] = pose_error(compose(seen, self.config['slots'][robot.ns]),
                                       slot_pose(self.config, station, robot.ns))['position_cm']
        return out

    # Base motions

    def publish_velocity(self, robot, velocity):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = map(float, velocity)
        robot.coop_pub.publish(msg)

    def move_bases(self, commands, timeout):
        """Publishes each robot's (vx, vy, wz) until its command function returns None."""
        pending = dict(commands)
        deadline = Deadline(self.now, timeout)
        while pending:
            self.check_break()
            if deadline.expired():
                raise RuntimeError(f'base motion timed out ({deadline.reason}): {list(pending)}')
            for robot in self.robots:
                if robot.ns not in pending:
                    continue
                v = pending[robot.ns]()
                self.publish_velocity(robot, v or (0.0, 0.0, 0.0))
                if v is None:
                    del pending[robot.ns]
            time.sleep(0.02)

    def straight(self, robot, distance):
        """Command function: straight along the current heading by odometry."""
        start = self.odom[robot.ns]
        x0, y0, yaw0 = start.position.x, start.position.y, yaw_of(start.orientation)
        sign = math.copysign(1.0, distance)

        def command():
            p = self.odom[robot.ns]
            dx, dy = p.position.x - x0, p.position.y - y0
            along = dx * math.cos(yaw0) + dy * math.sin(yaw0)
            across = -dx * math.sin(yaw0) + dy * math.cos(yaw0)
            left = sign * (distance - along)
            if left < 0.003:
                return None
            yaw = wrap(yaw_of(p.orientation) - yaw0)
            return (sign * min(DRIVE_SPEED, max(left, 0.02)), clip(-across, 0.03),
                    clip(-yaw, 0.1))
        return command


def spin(node):
    """Runs a server node until the launch is stopped."""
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    rclpy.try_shutdown()
