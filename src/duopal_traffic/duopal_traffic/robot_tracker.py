"""Detects and tracks the other robot with this robot's own front and rear lasers.

Scan points that fall in free map cells are clustered, the outline of a robot base is fitted
to each cluster and followed with a constant-velocity Kalman filter.
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from scipy.ndimage import distance_transform_edt
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from duopal_interfaces.msg import TrackedAgent, TrackedAgents
from duopal_traffic.geometry import LENGTH, WIDTH, clearance, rotation, wrap, yaw_of

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
# Outline of the omni base at laser height: half sides of the body, position of the two
# laser housings on opposite corners and their radius.
BODY = np.array([0.25, 0.16])
LASER = np.array([0.275, -0.185])
LASER_RADIUS = 0.033


def outline():
    """Points and outward normals of a robot base as seen at laser height."""
    points, normals = [], []
    for axis, other in ((0, 1), (1, 0)):
        for side in (-1.0, 1.0):
            along = np.arange(-BODY[other], BODY[other] + 1e-6, 0.01)
            p, n = np.zeros((len(along), 2)), np.zeros((len(along), 2))
            p[:, axis], p[:, other], n[:, axis] = side * BODY[axis], along, side
            points.append(p)
            normals.append(n)
    a = np.arange(0.0, 2 * math.pi, 0.3)
    ring = np.stack([np.cos(a), np.sin(a)], 1)
    for centre in (LASER, -LASER):
        points.append(centre + LASER_RADIUS * ring)
        normals.append(ring)
    return np.vstack(points), np.vstack(normals)


OUTLINE, NORMALS = outline()


def fit_robot(points, observer, yaws, prior=None, prior_weight=0.0):
    """Cost, position and yaw of the robot outline whose visible part best matches the points."""
    best = None
    for yaw in yaws:
        r = rotation(yaw)
        local, eye = points @ r, observer @ r
        lo, hi = local.min(0), local.max(0)
        # Behind the near side if the observer is outside the extent, else in its middle.
        centre = np.where(eye < lo, lo + BODY, np.where(eye > hi, hi - BODY, (lo + hi) / 2))
        visible = ((eye - centre - OUTLINE) * NORMALS).sum(1) > 0
        if not visible.any():
            continue
        model, normals = OUTLINE[visible], NORMALS[visible]
        tree = cKDTree(model)
        for _ in range(4):
            _, i = tree.query(local - centre)
            residual, n = local - centre - model[i], normals[i]
            # Point-to-line, with a weak point-to-point term along unobserved directions.
            A = n.T @ n + 0.1 * len(n) * np.eye(2)
            b = n.T @ (n * residual).sum(1) + 0.1 * residual.sum(0)
            centre = centre + np.linalg.solve(A, b)
        cost = np.minimum(tree.query(local - centre)[0], 0.1).mean()
        if prior is not None:
            cost += prior_weight * abs(math.sin(yaw - prior))
        if best is None or cost < best[0]:
            best = (cost, r @ centre, yaw)
    return best


class Track:
    def __init__(self, ident, t, position, yaw):
        self.id, self.t, self.born, self.hit = ident, t, t, t
        self.x = np.array([position[0], position[1], 0.0, 0.0])
        self.P = np.diag([0.05, 0.05, 0.2, 0.2])
        self.yaw, self.heading, self.hits = yaw, None, 1

    def predict(self, t, accel):
        dt = t - self.t
        self.t = t
        if dt <= 0:
            return
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        G = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + G @ G.T * accel ** 2

    def update(self, position, yaw, std):
        H = np.eye(2, 4)
        K = self.P @ H.T @ np.linalg.inv(H @ self.P @ H.T + np.eye(2) * std ** 2)
        self.x = self.x + K @ (position - H @ self.x)
        self.P = (np.eye(4) - K @ H) @ self.P
        self.hit, self.hits = self.t, self.hits + 1
        # The outline looks the same when turned by half a turn.
        self.yaw = yaw if abs(wrap(yaw - self.yaw)) <= math.pi / 2 else wrap(yaw + math.pi)

    def speed(self):
        return math.hypot(*self.x[2:])


# Scans kept until they can be processed.
PENDING_LIMIT = 100


class RobotTracker(Node):
    def __init__(self):
        super().__init__('robot_tracker', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        param = lambda name, value: self.declare_parameter(name, value).value
        self.ns = self.get_namespace().strip('/')
        self.margin = param('map_margin', 0.15)
        self.link = param('cluster_distance', 0.3)
        self.min_points = param('min_points', 5)
        self.extent = (param('min_extent', 0.15), param('max_extent', 1.0))
        self.max_range = param('max_range', 8.0)
        self.gate = param('gate', 0.7)
        self.fit_limit = param('fit_limit', 0.04)
        self.confirm = param('confirm_hits', 3)
        self.hold = param('hold_s', 1.0)
        self.accel = param('accel_std', 0.5)
        self.std = param('position_std', 0.05)
        self.heading_speed = param('heading_speed', 0.08)
        self.tracks, self.next_id = [], 1
        self.free = None
        self.pending, self.latest = [], {}
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pub = self.create_publisher(TrackedAgents, 'traffic/tracks', 10)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, LATCHED)
        for name in ('front', 'rear'):
            self.create_subscription(LaserScan, f'scan_{name}_raw',
                                     lambda m, name=name: self.keep(name, m),
                                     qos_profile_sensor_data)
        self.create_timer(0.02, self.process)

    def keep(self, name, scan):
        self.pending.append((name, scan))
        # Bounded while there is no map to process them against.
        del self.pending[:-PENDING_LIMIT]

    def on_map(self, msg):
        grid = np.array(msg.data, np.int8).reshape(msg.info.height, msg.info.width)
        self.resolution = msg.info.resolution
        self.origin = np.array([msg.info.origin.position.x, msg.info.origin.position.y])
        # Distance of every cell to the nearest cell that is not known to be free.
        free = np.pad((grid >= 0) & (grid < 50), 1)
        self.free = distance_transform_edt(free)[1:-1, 1:-1] * self.resolution

    def pose(self, frame, stamp):
        t = self.buffer.lookup_transform('map', frame, stamp).transform
        return np.array([t.translation.x, t.translation.y, yaw_of(t.rotation)]), t.rotation

    def points(self, scan):
        """Scan points in the map frame that are not explained by the map."""
        stamp = Time.from_msg(scan.header.stamp)
        t = self.buffer.lookup_transform('map', scan.header.frame_id, stamp).transform
        r = np.asarray(scan.ranges, float)
        a = scan.angle_min + scan.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > scan.range_min) & (r < min(scan.range_max, self.max_range))
        local = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]), np.zeros(ok.sum())], 1)
        q = t.rotation
        x, y, z, w = q.x, q.y, q.z, q.w
        # The lasers are mounted upside down, so the full rotation is needed.
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        world = (local @ R.T)[:, :2] + (t.translation.x, t.translation.y)
        cell = np.floor((world - self.origin) / self.resolution).astype(int)
        known = ((cell >= 0) & (cell < self.free.shape[::-1])).all(1)
        world, cell = world[known], cell[known]
        return world[self.free[cell[:, 1], cell[:, 0]] > self.margin]

    def process(self):
        while self.pending and self.free is not None:
            name, scan = self.pending[0]
            stamp = Time.from_msg(scan.header.stamp)
            try:
                points = self.points(scan)
                own, _ = self.pose(f'{self.ns}/base_footprint', stamp)
            except TransformException:
                newest = Time.from_msg(self.pending[-1][1].header.stamp)
                if (newest - stamp).nanoseconds > 5e8:
                    self.pending.pop(0)
                    continue
                return
            self.pending.pop(0)
            self.latest[name] = (stamp.nanoseconds * 1e-9, points)
            if name == 'front':
                self.step(scan.header.stamp, own, points)

    def clusters(self, points):
        if len(points) < self.min_points:
            return []
        pairs = cKDTree(points).query_pairs(self.link, output_type='ndarray')
        graph = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])),
                           shape=(len(points),) * 2)
        _, labels = connected_components(graph, directed=False)
        out = []
        for label in np.unique(labels):
            cluster = points[labels == label]
            size = np.linalg.norm(np.ptp(cluster, axis=0))
            if len(cluster) >= self.min_points and self.extent[0] <= size <= self.extent[1]:
                out.append(cluster)
        return out

    def step(self, stamp, own, points):
        t = stamp.sec + 1e-9 * stamp.nanosec
        rear = self.latest.get('rear')
        if rear and abs(rear[0] - t) < 0.15:
            points = np.vstack([points, rear[1]])
        if len(points):
            own_frame = (points - own[:2]) @ rotation(own[2])
            points = points[(np.abs(own_frame) > (LENGTH / 2, WIDTH / 2)).any(1)]
        for track in self.tracks:
            track.predict(t, self.accel)
        clusters = self.clusters(points)
        for track in sorted(self.tracks, key=lambda k: -k.hits):
            if not clusters:
                break
            distance = [np.linalg.norm(c.mean(0) - track.x[:2]) for c in clusters]
            i = int(np.argmin(distance))
            if distance[i] > self.gate:
                continue
            moving = track.speed() > 0.15
            prior = math.atan2(track.x[3], track.x[2]) if moving else track.yaw
            yaws = prior + np.radians(np.arange(-15.0, 16.0, 3.0))
            fit = fit_robot(clusters.pop(i), own[:2], yaws, prior, 0.02)
            if fit and fit[0] > self.fit_limit:
                fit = None
            if fit:
                track.update(fit[1], fit[2], self.std)
        for cluster in clusters:
            fit = fit_robot(cluster, own[:2], np.radians(np.arange(0.0, 180.0, 4.0)))
            if fit and fit[0] <= self.fit_limit and all(np.linalg.norm(fit[1] - k.x[:2]) > self.gate for k in self.tracks):
                self.tracks.append(Track(self.next_id, t, fit[1], fit[2]))
                self.next_id += 1
        self.tracks = [k for k in self.tracks
                       if t - k.hit <= (self.hold if k.hits >= self.confirm else 0.25)]
        self.publish(stamp, t, own)

    def publish(self, stamp, t, own):
        msg = TrackedAgents()
        msg.header.stamp, msg.header.frame_id = stamp, 'map'
        for track in self.tracks:
            if track.hits < self.confirm:
                continue
            if track.speed() > self.heading_speed:
                track.heading = math.atan2(track.x[3], track.x[2])
            heading = track.yaw if track.heading is None else track.heading
            agent = TrackedAgent(id=track.id, age=t - track.born, since_hit=t - track.hit,
                                 covariance=[float(v) for v in track.P.ravel()],
                                 clearance=float(clearance(own, (*track.x[:2], track.yaw))),
                                 bearing=float(wrap(math.atan2(*(track.x[:2] - own[:2])[::-1])
                                                    - own[2])))
            agent.pose.position.x, agent.pose.position.y = map(float, track.x[:2])
            agent.pose.orientation.z = math.sin(heading / 2)
            agent.pose.orientation.w = math.cos(heading / 2)
            agent.twist.linear.x, agent.twist.linear.y = map(float, track.x[2:])
            msg.agents.append(agent)
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = RobotTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
