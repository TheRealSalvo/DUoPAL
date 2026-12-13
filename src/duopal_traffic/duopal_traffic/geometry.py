import math

import numpy as np

# Footprint of the omni base, the same for both robots.
LENGTH, WIDTH = 0.72, 0.50
FOOTPRINT = np.array([[LENGTH, WIDTH], [LENGTH, -WIDTH], [-LENGTH, -WIDTH], [-LENGTH, WIDTH]]) / 2


def proximity_speed(gap, full_distance, slow_distance, full_speed, slow_speed):
    """Speed allowed at a clearance: full from full_distance, linear down to slow_speed."""
    ratio = min(max((gap - slow_distance) / (full_distance - slow_distance), 0.0), 1.0)
    return slow_speed + ratio * (full_speed - slow_speed)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def rotation(yaw):
    return np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])


def place(pose, polygon=FOOTPRINT):
    x, y, yaw = pose
    return polygon @ rotation(yaw).T + (x, y)


def point_segments(p, poly):
    a, b = poly, np.roll(poly, -1, axis=0)
    t = np.clip(((p - a) * (b - a)).sum(1) / ((b - a) ** 2).sum(1), 0.0, 1.0)
    return np.linalg.norm(p - a - t[:, None] * (b - a), axis=1).min()


def overlap(p, q):
    for poly in (p, q):
        for edge in np.roll(poly, -1, axis=0) - poly:
            n = np.array([-edge[1], edge[0]])
            a, b = p @ n, q @ n
            if a.max() < b.min() or b.max() < a.min():
                return False
    return True


def polygon_distance(p, q):
    """Distance between two convex polygons; 0 if they overlap."""
    if overlap(p, q):
        return 0.0
    return min(min(point_segments(v, q) for v in p), min(point_segments(v, p) for v in q))


def clearance(pose_a, pose_b):
    """Footprint-to-footprint distance of two robots."""
    return polygon_distance(place(pose_a), place(pose_b))


def inside(points, poly):
    """Which of the points lie in a convex polygon."""
    a, b = poly, np.roll(poly, -1, axis=0)
    cross = ((b - a)[None, :, 0] * (points[:, None, 1] - a[None, :, 1])
             - (b - a)[None, :, 1] * (points[:, None, 0] - a[None, :, 0]))
    return (cross >= 0).all(1) | (cross <= 0).all(1)
