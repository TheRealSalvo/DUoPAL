"""Fit of the panel, a horizontal rectangle of known size, to a point cloud."""
import math

import cv2
import numpy as np

LENGTH, WIDTH, THICKNESS = 1.0, 0.4, 0.01
VOXEL = 0.01
PLANE_DISTANCE = 0.004
CLUSTER_CELL = 0.03
MIN_POINTS = 200
SIZE_TOLERANCE = 0.04
# Share of the length that must be visible when one end leaves the image.
MIN_VISIBLE = 0.5


class NotFound(Exception):
    pass


def voxel(points, clipped):
    """Centroid per voxel; a voxel is clipped if any of its points is."""
    keys = np.floor(points / VOXEL).astype(np.int64)
    _, inverse, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    sums = np.zeros((len(counts), 3))
    np.add.at(sums, inverse, points)
    flags = np.zeros(len(counts), bool)
    np.logical_or.at(flags, inverse, clipped)
    return sums / counts[:, None], flags


def horizontal_plane(points, iterations=200, seed=0):
    """RANSAC plane within 10 deg of horizontal; inlier mask, refined by least squares."""
    rng = np.random.default_rng(seed)
    best = None
    for _ in range(iterations):
        a, b, c = points[rng.choice(len(points), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        norm = np.linalg.norm(normal)
        if norm < 1e-9 or abs(normal[2]) / norm < math.cos(math.radians(10.0)):
            continue
        inliers = np.abs((points - a) @ (normal / norm)) < PLANE_DISTANCE
        if best is None or inliers.sum() > best.sum():
            best = inliers
    if best is None:
        raise NotFound('no horizontal plane')
    centre = points[best].mean(axis=0)
    normal = np.linalg.svd(points[best] - centre, full_matrices=False)[2][2]
    return np.abs((points - centre) @ normal) < PLANE_DISTANCE


def largest_cluster(xy):
    cells = np.floor((xy - xy.min(axis=0)) / CLUSTER_CELL).astype(int)
    grid = np.zeros(cells.max(axis=0)[::-1] + 1, np.uint8)
    grid[cells[:, 1], cells[:, 0]] = 1
    labels = cv2.connectedComponents(grid, connectivity=8)[1]
    label = labels[cells[:, 1], cells[:, 0]]
    return label == np.bincount(label).argmax()


def extents(points, yaw):
    axes = np.array([[math.cos(yaw), math.sin(yaw)], [-math.sin(yaw), math.cos(yaw)]])
    local = points @ axes.T
    return local.min(axis=0), local.max(axis=0), axes, local


def fit_rectangle(xy, clipped, yaw_guess):
    """Centre, yaw and side lengths of the outline, using the known size for a cut end."""
    hull = cv2.convexHull(xy.astype(np.float32)).reshape(-1, 2).astype(float)

    def area(yaw):
        low, high, _, _ = extents(hull, yaw)
        return float(np.prod(high - low))
    yaw = min(yaw_guess + np.radians(np.arange(-30.0, 30.5, 1.0)), key=area)
    yaw = min(yaw + np.radians(np.arange(-1.0, 1.01, 0.05)), key=area)
    low, high, axes, local = extents(xy, yaw)
    size = high - low
    cut = [bool(clipped[local[:, 0] < low[0] + 0.02].any()),
           bool(clipped[local[:, 0] > high[0] - 0.02].any())]
    centre = (low + high) / 2
    if abs(size[0] - LENGTH) > SIZE_TOLERANCE:
        if size[0] > LENGTH or size[0] < MIN_VISIBLE * LENGTH or cut[0] == cut[1]:
            raise NotFound(f'length {size[0]:.3f} m, ends cut {cut}')
        centre[0] = high[0] - LENGTH / 2 if cut[0] else low[0] + LENGTH / 2
    if abs(size[1] - WIDTH) > SIZE_TOLERANCE:
        raise NotFound(f'width {size[1]:.3f} m')
    error = abs(size[1] - WIDTH) if any(cut) else max(abs(size[0] - LENGTH), abs(size[1] - WIDTH))
    return axes.T @ centre, float(yaw), size, float(error)


def fit_panel(points, clipped, yaw_guess):
    """Panel pose (x, y, z, yaw), outline size and size error from the points near the station."""
    if len(points) < MIN_POINTS:
        raise NotFound(f'{len(points)} points near the station')
    points, clipped = voxel(points, clipped)
    mask = horizontal_plane(points)
    points, clipped = points[mask], clipped[mask]
    mask = largest_cluster(points[:, :2])
    points, clipped = points[mask], clipped[mask]
    if len(points) < MIN_POINTS:
        raise NotFound(f'{len(points)} points on the largest plane cluster')
    centre, yaw, size, error = fit_rectangle(points[:, :2], clipped, yaw_guess)
    z = float(np.median(points[:, 2])) - THICKNESS / 2
    return (float(centre[0]), float(centre[1]), z, yaw), size, error
