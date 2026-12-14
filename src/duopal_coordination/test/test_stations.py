import math

import pytest

from duopal_coordination.stations import (PRE_SLOT, compose, panel_in_slot, pre_slot_pose,
                                          slot_pose)

CONFIG = {'stations': {'a': (-4.5, -1.5, 0.0), 'turned': (1.0, 2.0, math.pi / 2)},
          'slots': {'tiago_1': (-1.25, 0.3, 0.0), 'tiago_2': (1.25, -0.3, math.pi)}}


def test_slot_poses_follow_the_station_heading():
    assert slot_pose(CONFIG, 'a', 'tiago_1') == pytest.approx((-5.75, -1.2, 0.0))
    assert slot_pose(CONFIG, 'turned', 'tiago_1') == pytest.approx((0.7, 0.75, math.pi / 2))


def test_pre_slot_is_behind_the_slot():
    for ns in CONFIG['slots']:
        slot, pre = slot_pose(CONFIG, 'a', ns), pre_slot_pose(CONFIG, 'a', ns)
        assert math.dist(slot[:2], pre[:2]) == pytest.approx(PRE_SLOT)
        assert compose(pre, (PRE_SLOT, 0.0, 0.0)) == pytest.approx(slot)


@pytest.mark.parametrize('ns', ['tiago_1', 'tiago_2'])
def test_panel_in_slot_leads_back_to_the_station(ns):
    for station, pose in CONFIG['stations'].items():
        x, y = panel_in_slot(CONFIG, ns)
        centre = compose(slot_pose(CONFIG, station, ns), (x, y, 0.0))
        assert centre[:2] == pytest.approx(pose[:2])


def test_compose_wraps_the_heading():
    assert compose((0.0, 0.0, 3.0), (0.0, 0.0, 1.0))[2] == pytest.approx(4.0 - 2 * math.pi)
