import math

import numpy as np
import pytest

from duopal_coordination.formation_cmd import leader_velocity
from duopal_coordination.formation_pose import offset_velocity, panel_offset

LIMITS = (0.1, 0.05, 0.13)


def test_translation_turned_into_the_leader_frame():
    # A leader facing the formation's +y: forwards of the formation is to its right.
    out = leader_velocity((0.05, 0.0, 0.0), (-1.25, 0.3, math.pi / 2), LIMITS)
    assert out == pytest.approx((0.0, -0.05, 0.0), abs=1e-12)


def test_rotation_adds_omega_cross_r():
    out = leader_velocity((0.02, 0.0, 0.04), (-1.25, 0.3, 0.0), LIMITS)
    assert out == pytest.approx((0.02 - 0.04 * 0.3, 0.04 * -1.25, 0.04))


def test_formation_limits_scale_the_whole_twist():
    out = leader_velocity((0.3, 0.0, 0.1), (0.0, 0.0, 0.0), LIMITS)
    assert out == pytest.approx((0.1, 0.0, 0.1 / 3))


def test_base_speed_cap():
    rx, ry = -1.25, 0.3
    vx, vy, w = leader_velocity((0.0, -0.1, 0.05), (rx, ry, 0.0), LIMITS)
    follower = math.hypot(vx - 2 * -w * ry, vy - 2 * w * rx)
    assert max(math.hypot(vx, vy), follower) == pytest.approx(0.13)
    assert w < 0.05


def test_panel_offset_is_wrist_times_grasp():
    wrist = np.eye(4)
    wrist[:2, :2] = [[0.0, -1.0], [1.0, 0.0]]
    wrist[:2, 3] = (0.5, 0.1)
    grasp = np.eye(4)
    grasp[0, 3] = 0.5
    assert panel_offset(wrist, grasp) == pytest.approx((0.5, 0.6, math.pi / 2))


def test_velocity_of_the_panel_centre():
    # Pure turn of the leader: the centre one metre ahead moves to the left.
    assert offset_velocity((1.0, 0.0, 0.0), (0.0, 0.0, 0.1)) == pytest.approx((0.0, 0.1, 0.1))
    assert offset_velocity((0.0, 0.0, math.pi / 2), (0.1, 0.0, 0.0)) == pytest.approx(
        (0.0, -0.1, 0.0), abs=1e-12)
