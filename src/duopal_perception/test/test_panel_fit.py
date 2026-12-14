import math

import numpy as np
import pytest

from duopal_perception.panel_fit import LENGTH, THICKNESS, WIDTH, NotFound, fit_panel


def panel(x, y, z, yaw, length=LENGTH, width=WIDTH, step=0.008):
    """Points on the top face of a panel centred at (x, y, z)."""
    u, v = np.meshgrid(np.arange(-length / 2, length / 2 + 1e-9, step),
                       np.arange(-width / 2, width / 2 + 1e-9, step))
    c, s = math.cos(yaw), math.sin(yaw)
    points = np.stack([x + c * u - s * v, y + s * u + c * v,
                       np.full(u.shape, z + THICKNESS / 2)], axis=2)
    return points.reshape(-1, 3)


def none_clipped(points):
    return np.zeros(len(points), bool)


def test_pose_of_a_full_panel():
    points = panel(1.2, -0.3, 0.755, 0.2)
    pose, size, error = fit_panel(points, none_clipped(points), 0.0)
    assert pose[:3] == pytest.approx((1.2, -0.3, 0.755), abs=0.01)
    assert pose[3] == pytest.approx(0.2, abs=math.radians(1.0))
    assert size == pytest.approx((LENGTH, WIDTH), abs=0.02)
    assert error < 0.02


def test_end_outside_the_image_is_completed_by_the_known_length():
    points = panel(0.0, 0.0, 0.755, 0.0)
    points = points[points[:, 0] < 0.2]
    clipped = points[:, 0] > 0.18
    pose, _, _ = fit_panel(points, clipped, 0.0)
    assert pose[0] == pytest.approx(0.0, abs=0.015)


def test_wrong_size_is_rejected():
    points = panel(0.0, 0.0, 0.755, 0.0, width=0.6)
    with pytest.raises(NotFound, match='width'):
        fit_panel(points, none_clipped(points), 0.0)


def test_too_few_points():
    with pytest.raises(NotFound):
        fit_panel(np.zeros((10, 3)), np.zeros(10, bool), 0.0)
