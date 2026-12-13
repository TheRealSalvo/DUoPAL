"""Traffic rules R1-R7 of one robot, from its own state, plan, tracker and a-priori zones."""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from nav2_msgs.msg import CostmapFilterInfo, SpeedLimit
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from scipy.ndimage import distance_transform_edt, label
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from duopal_interfaces.msg import TrackedAgents, TrafficFlags
from duopal_traffic.geometry import (LENGTH, WIDTH, clearance, inside, overlap, place,
                                     point_segments, proximity_speed, wrap, yaw_of)
from duopal_traffic.worlds import zones_config

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
MODES = ('single', 'carrying')
FLAGS = ('yield_right', 'head_on', 'corridor_occupied', 'slot_conflict', 'estop')
RULE = {'yield_right': 'R1 yield right', 'head_on': 'R2 head-on',
        'corridor_occupied': 'R3 corridor', 'slot_conflict': 'R5 slot', 'estop': 'R7 e-stop'}
STEP = 0.1


class Route:
    """Remaining global plan, sampled by arc length from the robot."""

    def __init__(self, pose, points):
        if points is None or len(points) < 2:
            points = np.array([pose[:2]])
        i = int(np.argmin(np.linalg.norm(points - pose[:2], axis=1)))
        self.xy = np.vstack([pose[:2], points[i + 1:]])
        self.s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(self.xy, axis=0), axis=1))])
        self.length, self.yaw = float(self.s[-1]), pose[2]

    def at(self, s):
        s = min(s, self.length)
        return np.array([np.interp(s, self.s, self.xy[:, 0]), np.interp(s, self.s, self.xy[:, 1])])

    def heading(self, s):
        a, b = self.at(max(s - 0.2, 0.0)), self.at(s + 0.2)
        if np.linalg.norm(b - a) < 0.05:
            return self.yaw
        return math.atan2(*(b - a)[::-1])

    def course(self):
        """Direction of travel; the omni base need not face it."""
        if self.length < 0.2:
            return self.yaw
        return math.atan2(*(self.at(2.0) - self.xy[0])[::-1])

    def samples(self, ahead=None):
        end = self.length if ahead is None else min(ahead, self.length)
        s = np.arange(0.0, end + 1e-6, STEP)
        return s, np.stack([np.interp(s, self.s, self.xy[:, 0]), np.interp(s, self.s, self.xy[:, 1])], 1)


class TrafficRules(Node):
    def __init__(self):
        super().__init__('traffic_rules', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        param = lambda name, value: self.declare_parameter(name, value).value
        self.ns = self.get_namespace().strip('/')
        self.mode = param('mode', 'single')
        self.enable_r2 = param('enable_r2', False)
        self.enable_r5 = param('enable_r5', False)
        zones = zones_config(param('world', 'duopal_room')) or {}
        self.corridors = [(c['name'], np.array(c['polygon']), np.array(c['entrances']))
                          for c in zones.get('corridors', [])]
        self.slots = [(s['owner'], np.array(s['polygon'])) for s in zones.get('slots', [])]
        self.cruise = param('cruise_speed', 0.3)
        self.conflict = param('conflict_distance', 1.2)
        self.horizon = param('horizon', 8.0)
        self.headon_angle = math.radians(param('headon_half_angle_deg', 30.0))
        self.headon_lateral = param('headon_lateral', 1.0)
        self.keep_right = param('keep_right_offset', 0.6)
        self.lane_margin = param('lane_margin', 0.1)
        self.lane_width = param('lane_keepout_width', 1.5)
        self.follow = (param('follow_stop', 0.8), param('follow_full', 1.5))
        self.lookahead = param('corridor_lookahead', 3.0)
        self.estop = param('estop_distance', 0.65)
        self.slow = (param('slow_full_distance', 2.0), param('slow_distance', 1.0))
        self.slow_speed = param('slow_speed', 0.1)
        self.hold = param('hold_s', 1.0)
        self.estop_wait = param('estop_wait', 5.0)
        # Of two robots held by the e-stop, only the one with the higher ID backs away.
        self.backs_off = self.ns == max(param('robots', ['tiago_1', 'tiago_2']))
        self.heading_window = param('headon_window_s', 1.5)
        self.moving = param('moving_speed', 0.1)
        self.mask_margin = param('slot_mask_margin', 0.9)
        # Keep-out distance around a robot that stands still, and how long it must have stood.
        self.parked_margin = param('plan_around_margin', 1.05)
        self.parked_after = param('standing_s', 2.0)
        # Since when each track stands, the last evaluated standing robot and its keep-out area.
        self.still, self.parked_state, self.parked = {}, None, None
        self.parked_seen, self.parked_time = 0.0, 0.0
        self.goal, self.free = None, None

        self.plan, self.velocity, self.tracks, self.map = None, np.zeros(2), None, None
        self.last_true = {}
        self.yielding, self.motion = set(), {}
        # Head-on encounter in progress, and the keep-out area on the left while it lasts.
        self.encounter, self.lane = None, None
        # Start and last instant of the running e-stop, and end of the back-off request.
        self.estop_since, self.estop_last, self.back_until = None, 0.0, 0.0
        self.other = np.zeros(2)
        # Recent velocities of each track: head-on is judged on their mean, so that the other
        # robot moving over does not hide that it was coming.
        self.history = {}
        self.limit, self.limit_time, self.marker_time = None, 0.0, 0.0
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pub = self.create_publisher(TrafficFlags, 'traffic/flags', 10)
        self.limit_pub = self.create_publisher(SpeedLimit, 'speed_limit', 10)
        self.marker_pub = self.create_publisher(MarkerArray, 'traffic/markers', 10)
        self.mask_pub = self.create_publisher(OccupancyGrid, 'traffic/keepout_mask', LATCHED)
        self.info_pub = self.create_publisher(CostmapFilterInfo, 'traffic/keepout_info', LATCHED)
        # The command gate follows the mode of the rules.
        self.mode_pub = self.create_publisher(String, 'traffic/mode', LATCHED)
        self.mode_pub.publish(String(data=self.mode))
        self.clear = self.create_client(ClearEntireCostmap,
                                        'global_costmap/clear_entirely_global_costmap')
        self.create_subscription(OccupancyGrid, 'map', self.on_map, LATCHED)
        self.create_subscription(Path, 'plan', self.on_plan, 10)
        self.create_subscription(Odometry, 'mobile_base_controller/odometry', self.on_odometry, 10)
        self.create_subscription(TrackedAgents, 'traffic/tracks', self.on_tracks, 10)
        self.add_on_set_parameters_callback(self.on_parameters)
        self.create_timer(0.05, self.tick)

    # Inputs

    def on_map(self, msg):
        self.map = msg.info
        free = np.array(msg.data).reshape(msg.info.height, msg.info.width) == 0
        # Cells the robot's centre can cross.
        self.free = distance_transform_edt(free) * msg.info.resolution > WIDTH / 2
        self.publish_mask()

    def on_plan(self, msg):
        self.plan = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses])
        if len(self.plan):
            self.goal = self.plan[-1]

    def on_odometry(self, msg):
        v = msg.twist.twist.linear
        self.velocity = np.array([v.x, v.y])

    def on_tracks(self, msg):
        self.tracks = msg

    def on_parameters(self, parameters):
        for p in parameters:
            if p.name == 'mode':
                if p.value not in MODES:
                    return SetParametersResult(successful=False, reason=f'mode: {MODES}')
                if p.value != self.mode:
                    self.mode = p.value
                    self.mode_pub.publish(String(data=self.mode))
                    self.publish_mask()
                    if self.clear.service_is_ready():
                        self.clear.call_async(ClearEntireCostmap.Request())
        return SetParametersResult(successful=True)

    # Keep-out areas of the global costmap: other robots' slots, corridors when carrying

    def cells_of(self, areas):
        """Map cells within the margin of any of the (polygon, margin) areas."""
        info = self.map
        x = info.origin.position.x + (np.arange(info.width) + 0.5) * info.resolution
        y = info.origin.position.y + (np.arange(info.height) + 0.5) * info.resolution
        cells = np.stack(np.meshgrid(x, y), axis=2).reshape(-1, 2)
        mask = np.zeros(len(cells), bool)
        for polygon, margin in areas:
            lo, hi = polygon.min(0) - margin, polygon.max(0) + margin
            near = np.nonzero(((cells >= lo) & (cells <= hi)).all(1))[0]
            mask[near] |= inside(cells[near], polygon)
            if margin > 0:
                mask[near] |= np.array(
                    [point_segments(c, polygon) <= margin for c in cells[near]], bool)
        return mask

    def publish_mask(self):
        if self.map is None:
            return
        info = self.map
        if self.mode == 'carrying':
            areas, margin = [polygon for _, polygon, _ in self.corridors], 0.0
        else:
            areas = [polygon for owner, polygon in self.slots
                     if self.enable_r5 and owner != self.ns]
            margin = self.mask_margin
        areas = [(polygon, margin) for polygon in areas]
        if self.lane is not None:
            areas.append((self.lane, 0.0))
        if self.parked is not None:
            areas.append(self.parked)
        mask = self.cells_of(areas)
        grid = OccupancyGrid(info=info, data=(mask * 100).astype(np.int8).tolist())
        grid.header.frame_id = 'map'
        self.mask_pub.publish(grid)
        filter_info = CostmapFilterInfo(type=0, filter_mask_topic=f'/{self.ns}/traffic/keepout_mask',
                                        base=0.0, multiplier=1.0)
        filter_info.header.frame_id = 'map'
        self.info_pub.publish(filter_info)
        self.get_logger().info(f'keep-out mask: {len(areas)} areas, mode {self.mode}')

    # A standing robot: planned around at the e-stop distance

    def cuts_off(self, pose, area):
        """Whether the area separates the robot from a goal that lies outside it."""
        if self.goal is None:
            return False
        info = self.map
        free = self.free & ~self.cells_of([area]).reshape(self.free.shape)
        origin = np.array([info.origin.position.x, info.origin.position.y])
        own, goal = (((p - origin) / info.resolution).astype(int)[::-1]
                     for p in (pose[:2], self.goal))
        if point_segments(self.goal, area[0]) <= area[1]:
            return False
        regions = label(free)[0]
        own, goal = regions[tuple(own)], regions[tuple(goal)]
        return bool(own and goal and own != goal)

    def update_parked(self, now, pose, standing):
        if self.map is None or now - self.parked_time < 0.5:
            return
        state = None
        if standing is not None:
            polygon = place((*standing[0], standing[1]))
            # The robot's own position stays outside, or no plan could start.
            margin = min(self.parked_margin, point_segments(pose[:2], polygon) - 0.1)
            if margin > 0.3:
                state = (standing[0], polygon, margin,
                         pose[:2] if self.goal is None else self.goal)
            self.parked_seen = now
        elif now - self.parked_seen < 3.0:
            return
        old = self.parked_state
        if (state is None and old is None) or (
                state is not None and old is not None
                and np.linalg.norm(state[0] - old[0]) < 0.2
                and np.linalg.norm(state[3] - old[3]) < 0.2
                and -0.05 < state[2] - old[2] < 0.15):
            return
        self.parked_state, self.parked_time = state, now
        area = None if state is None else (state[1], state[2])
        if area is not None and self.cuts_off(pose, area):
            area = None
        if area is None and self.parked is None:
            return
        self.parked = area
        self.publish_mask()
        if self.clear.service_is_ready():
            self.clear.call_async(ClearEntireCostmap.Request())

    # Rules

    def agents(self, now):
        """Tracked robots propagated to now: id, position, velocity, heading."""
        if self.tracks is None:
            return []
        dt = now - Time.from_msg(self.tracks.header.stamp).nanoseconds * 1e-9
        # While carrying, the only other robot is the partner, which is not traffic.
        if dt > 1.2 or self.mode == 'carrying':
            return []
        out = []
        for a in self.tracks.agents:
            v = np.array([a.twist.linear.x, a.twist.linear.y])
            p = np.array([a.pose.position.x, a.pose.position.y]) + v * max(dt, 0.0)
            out.append((a.id, p, v, yaw_of(a.pose.orientation)))
        return out

    def crossing_conflict(self, route, p, v, heading):
        for t in np.arange(0.0, self.horizon + 1e-6, 0.25):
            s = self.cruise * t
            own = route.at(s)
            other = p + v * t
            if np.linalg.norm(own - other) > self.conflict + LENGTH + WIDTH:
                continue
            yaw = route.yaw if s < 0.2 else route.heading(s)
            if clearance((*own, yaw), (*other, heading)) < self.conflict:
                return own
        return None

    def update_encounter(self, now, pose, agents):
        """Ends the encounter once the other robot is behind; keeps the left side closed until then."""
        e = self.encounter
        if e is None:
            return
        e['shifted'] = max(e['shifted'], float((pose[:2] - e['start']) @ -e['left']))
        if agents:
            e['seen'] = now
        passed = agents and all((p - pose[:2]) @ e['forward'] < 0 for _, p, _, _ in agents)
        if passed or now - e['seen'] > 3.0 or now - e['since'] > 20.0:
            self.encounter = None
            if self.lane is not None:
                self.lane = None
                self.publish_mask()
            return
        # The area follows the shift, so that the robot itself is never inside it.
        if (self.mode == 'single' and e['shifted'] >= 0.5 * self.keep_right
                and e['shifted'] > e['lane'] + 0.05):
            e['lane'] = e['shifted']
            edge = self.lane_margin - e['shifted']
            self.lane = np.array([e['start'] + a * e['forward'] + b * e['left'] for a, b in (
                (-0.5, edge), (e['ahead'] + 1.0, edge),
                (e['ahead'] + 1.0, self.lane_width), (-0.5, self.lane_width))])
            self.publish_mask()

    def rules(self, now, pose, route):
        found = {}
        own_velocity = np.array([math.cos(pose[2]) * self.velocity[0] - math.sin(pose[2]) * self.velocity[1],
                                 math.sin(pose[2]) * self.velocity[0] + math.cos(pose[2]) * self.velocity[1]])
        course_own = route.course()
        forward = np.array([math.cos(course_own), math.sin(course_own)])
        left = np.array([-forward[1], forward[0]])
        scale, standing = 1.0, None
        agents = self.agents(now)
        for ident, p, v, heading in agents:
            rel = p - pose[:2]
            x, y = rel @ forward, rel @ left
            speed = float(np.linalg.norm(v))
            course = math.atan2(v[1], v[0])
            gap = clearance(pose, (*p, heading))
            if speed > self.moving:
                self.motion[ident] = (now, course)

            if gap < self.estop:
                found['estop'] = (p, f'robot {ident} at {gap:.2f} m')
                self.other = p

            # Proximity speed limit
            scale = min(scale, proximity_speed(gap, *self.slow, self.cruise,
                                               self.slow_speed) / self.cruise)

            past = [e for e in self.history.get(ident, []) if now - e[0] < self.heading_window]
            self.history[ident] = past + [(now, v)]
            mean = np.mean([e[1] for e in self.history[ident]], axis=0)
            mean_turn = abs(wrap(math.atan2(mean[1], mean[0]) - course_own))

            if np.linalg.norm(mean) > self.moving:
                self.still.pop(ident, None)
            elif now - self.still.setdefault(ident, now) >= self.parked_after:
                standing = (p, heading)

            # R1
            if speed > self.moving and route.length > 0.2 and self.encounter is None:
                point = self.crossing_conflict(route, p, v, heading)
                if point is not None and (ident in self.yielding or (
                        y < 0 and math.radians(45) < mean_turn < math.pi - self.headon_angle)):
                    self.yielding.add(ident)
                    found['yield_right'] = (point, f'robot {ident} crossing from the right')
                elif not self.active('yield_right', now):
                    self.yielding.discard(ident)

            # R2
            opposite = mean_turn >= math.pi - self.headon_angle
            closing = -float(rel @ (mean - own_velocity)) / max(np.linalg.norm(rel), 1e-3)
            head_on = (self.enable_r2 and np.linalg.norm(mean) > self.moving and x > 0
                       and abs(math.atan2(y, x)) <= self.headon_angle
                       and opposite and abs(y) < self.headon_lateral
                       and closing > 0.05 and x / closing < self.horizon)
            if self.encounter and self.encounter['shifted'] >= 0.5 * self.keep_right:
                # This robot has already moved over for this encounter.
                head_on = False
                self.last_true.pop('head_on', None)
            if head_on:
                if self.encounter is None:
                    self.encounter = {'start': pose[:2].copy(), 'forward': forward, 'left': left,
                                      'ahead': x, 'since': now, 'seen': now, 'shifted': 0.0,
                                      'lane': 0.0}
                found['head_on'] = (p, f'robot {ident} head-on')

            # R3
            for name, polygon, entrances in self.corridors:
                if inside(pose[None, :2], polygon)[0]:
                    continue
                _, points = route.samples(self.lookahead)
                entering = inside(points, polygon)
                if not entering.any():
                    continue
                entry = points[np.argmax(entering)]
                through = points[entering][-1] - entry
                if np.linalg.norm(through) < 0.2:
                    through = polygon.mean(0) - entry
                opposing = float(mean @ through) < 0.0
                far = max(entrances, key=lambda e: np.linalg.norm(e.mean(0) - entry))
                occupied = overlap(place((*p, heading)), polygon)
                approaching = (speed > self.moving and v @ (polygon.mean(0) - p) > 0
                               and point_segments(p, far) < 1.0)
                standing = np.linalg.norm(mean) <= self.moving
                if (occupied and (standing or opposing)) or (approaching and opposing):
                    found['corridor_occupied'] = (entry, f'robot {ident} in {name}')

            # R4
            moved, last_course = self.motion.get(ident, (-math.inf, 0.0))
            if now - moved < 5.0:
                s, points = route.samples(4.0)
                distance = np.linalg.norm(points - p, axis=1)
                i = int(np.argmin(distance))
                if (distance[i] < 0.6 and s[i] > 0.3 and x > 0
                        and abs(wrap(last_course - route.heading(s[i]))) <= math.radians(45)):
                    stop, full = self.follow
                    ratio = min(max((gap - stop) / (full - stop), 0.0), 1.0)
                    for _, polygon, _ in self.corridors:
                        if inside(p[None], polygon)[0] and inside(points, polygon).any():
                            ratio = min(ratio, speed / self.cruise)
                    scale = min(scale, ratio)

        # R5
        if self.enable_r5 and self.mode == 'single':
            _, points = route.samples()
            for owner, polygon in self.slots:
                if owner != self.ns and inside(points, polygon).any():
                    found['slot_conflict'] = (points[np.argmax(inside(points, polygon))],
                                              f'path crosses the slot of {owner}')
        self.update_encounter(now, pose, agents)
        self.update_parked(now, pose, standing)
        return found, scale

    def active(self, flag, now):
        hold = 0.5 if flag == 'estop' else self.hold
        return now - self.last_true.get(flag, -math.inf) < hold

    def back_off_due(self, estop, now):
        """True for a moment each time the e-stop has lasted estop_wait."""
        if not self.backs_off:
            return False
        if estop:
            self.estop_since = now if self.estop_since is None else self.estop_since
            self.estop_last = now
            if now - self.estop_since >= self.estop_wait:
                self.estop_since, self.back_until = now, now + 1.0
                self.get_logger().info(
                    f'back-off requested after {self.estop_wait:.0f} s of e-stop')
        elif now - self.estop_last > 1.0:
            # Short gaps of an e-stop at its threshold do not restart the wait.
            self.estop_since = None
        return estop and now < self.back_until

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        try:
            t = self.buffer.lookup_transform('map', f'{self.ns}/base_footprint', Time()).transform
        except TransformException:
            return
        pose = np.array([t.translation.x, t.translation.y, yaw_of(t.rotation)])
        if self.plan is not None and len(self.plan) and np.linalg.norm(self.plan[-1] - pose[:2]) < 0.15:
            self.plan = None
        route = Route(pose, self.plan)
        found, scale = self.rules(now, pose, route)

        msg = TrafficFlags(speed_scale=float(scale))
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        reasons = []
        for flag in FLAGS:
            if flag in found:
                self.last_true[flag] = now
            if self.active(flag, now):
                setattr(msg, flag, True)
                reasons.append(found[flag][1] if flag in found else f'{flag} (holding)')
        for flag in FLAGS:
            if flag in found:
                msg.conflict_point = Point(x=float(found[flag][0][0]), y=float(found[flag][0][1]))
                break
        msg.reason = '; '.join(reasons)
        msg.back_off = self.back_off_due(msg.estop, now)
        msg.other = Point(x=float(self.other[0]), y=float(self.other[1]))
        self.pub.publish(msg)

        percentage = 0.0 if scale > 0.999 else max(100.0 * scale, 1.0)
        if self.limit is None or abs(percentage - self.limit) > 2.0 or now - self.limit_time > 0.5:
            limit = SpeedLimit(percentage=True, speed_limit=float(percentage))
            limit.header = msg.header
            self.limit_pub.publish(limit)
            self.limit, self.limit_time = percentage, now
        if now - self.marker_time > 0.2:
            self.marker_time = now
            self.markers(msg, pose, self.agents(now))

    def markers(self, flags, pose, agents):
        out = [Marker(action=Marker.DELETEALL)]

        def marker(kind, x, y, z, size, rgba, ns):
            m = Marker(ns=ns, id=len(out), type=kind, action=Marker.ADD)
            m.header = flags.header
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), z
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = size
            m.color.r, m.color.g, m.color.b, m.color.a = rgba
            out.append(m)
            return m

        for ident, p, v, heading in agents:
            m = marker(Marker.CUBE, *p, 0.2, (LENGTH, WIDTH, 0.1), (1.0, 0.0, 1.0, 0.5), 'track')
            m.pose.orientation.z, m.pose.orientation.w = math.sin(heading / 2), math.cos(heading / 2)
            a = marker(Marker.ARROW, 0.0, 0.0, 0.0, (0.05, 0.1, 0.1), (1.0, 0.0, 1.0, 1.0), 'velocity')
            a.points = [Point(x=float(p[0]), y=float(p[1]), z=0.3),
                        Point(x=float(p[0] + 2 * v[0]), y=float(p[1] + 2 * v[1]), z=0.3)]
        lines = [RULE[f] for f in FLAGS if getattr(flags, f)]
        if flags.speed_scale < 0.999:
            lines.append(f'R4 speed {flags.speed_scale:.0%}')
        if lines:
            color = (1.0, 0.1, 0.1, 1.0) if flags.estop else (1.0, 0.6, 0.0, 1.0)
            marker(Marker.TEXT_VIEW_FACING, pose[0], pose[1], 1.8, (0.0, 0.0, 0.25), color,
                   'flags').text = f'{self.ns}: ' + ', '.join(lines)
        if any(getattr(flags, f) for f in FLAGS):
            marker(Marker.SPHERE, flags.conflict_point.x, flags.conflict_point.y, 0.1,
                   (0.15, 0.15, 0.15), (1.0, 0.0, 0.0, 0.8), 'conflict')
        self.marker_pub.publish(MarkerArray(markers=out))


def main():
    rclpy.init()
    node = TrafficRules()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
