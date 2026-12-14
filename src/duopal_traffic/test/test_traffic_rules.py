"""The rules on synthetic tracks, without a ROS graph."""
import math

import numpy as np
import pytest
from builtin_interfaces.msg import Time

from duopal_interfaces.msg import TrackedAgent, TrackedAgents
from duopal_traffic.traffic_rules import Route, TrafficRules

CORRIDOR = ('corridor', np.array([[-2.0, -0.475], [2.0, -0.475], [2.0, 0.475], [-2.0, 0.475]]),
            np.array([[[-2.0, -0.475], [-2.0, 0.475]], [[2.0, -0.475], [2.0, 0.475]]]))
NOW = 100.0


def rules_of(agents=(), corridors=(), mode='single', velocity=(0.3, 0.0)):
    """A TrafficRules with its default parameters and the given tracks (x, y, heading, speed)."""
    r = TrafficRules.__new__(TrafficRules)
    r.__dict__.update(
        ns='tiago_1', mode=mode, enable_r2=False, enable_r5=False, corridors=list(corridors),
        slots=[], cruise=0.3, conflict=1.2, horizon=8.0, headon_angle=math.radians(30.0),
        headon_lateral=1.0, keep_right=0.6, lane_margin=0.1, lane_width=1.5, follow=(0.8, 1.5),
        lookahead=3.0, estop=0.65, slow=(2.0, 1.0), slow_speed=0.1, hold=1.0, moving=0.1,
        heading_window=1.5, parked_margin=1.05, parked_after=2.0, still={}, parked_state=None,
        parked=None, parked_seen=0.0, parked_time=0.0, goal=None, free=None, map=None,
        velocity=np.array(velocity), last_true={}, yielding=set(), motion={}, encounter=None,
        lane=None, other=np.zeros(2), history={})
    message = TrackedAgents()
    message.header.stamp = Time(sec=int(NOW))
    for i, (x, y, heading, speed) in enumerate(agents):
        a = TrackedAgent(id=i)
        a.pose.position.x, a.pose.position.y = float(x), float(y)
        a.pose.orientation.z, a.pose.orientation.w = math.sin(heading / 2), math.cos(heading / 2)
        a.twist.linear.x, a.twist.linear.y = speed * math.cos(heading), speed * math.sin(heading)
        message.agents.append(a)
    r.tracks = message
    return r


def evaluate(r, pose, goal):
    pose = np.array(pose, float)
    path = np.linspace(pose[:2], goal, 100)
    return r.rules(NOW, pose, Route(pose, path))


def test_no_other_robot():
    found, scale = evaluate(rules_of(), (0, 0, 0), (5, 0))
    assert found == {} and scale == 1.0


def test_r1_yields_to_a_robot_from_the_right():
    r = rules_of([(2.0, -2.0, math.pi / 2, 0.3)])
    found, _ = evaluate(r, (0, 0, 0), (5, 0))
    assert 'yield_right' in found


def test_r1_does_not_yield_to_a_robot_from_the_left():
    r = rules_of([(2.0, 2.0, -math.pi / 2, 0.3)])
    found, _ = evaluate(r, (0, 0, 0), (5, 0))
    assert 'yield_right' not in found


def test_r3_waits_for_an_opposing_robot_in_the_corridor():
    r = rules_of([(0.5, 0.0, math.pi, 0.3)], [CORRIDOR])
    found, _ = evaluate(r, (-3.0, 0, 0), (5, 0))
    assert 'corridor_occupied' in found


def test_r3_lets_a_robot_of_the_same_direction_through():
    r = rules_of([(0.5, 0.0, 0.0, 0.3)], [CORRIDOR])
    found, _ = evaluate(r, (-3.5, 0, 0), (5, 0))
    assert 'corridor_occupied' not in found


def test_r3_with_a_standing_robot_in_the_corridor():
    r = rules_of([(0.5, 0.0, 0.0, 0.0)], [CORRIDOR])
    # Long enough that the robot also counts as standing still.
    r.still = {0: NOW - 10.0}
    found, _ = evaluate(r, (-3.0, 0, 0), (5, 0))
    assert 'corridor_occupied' in found


def test_r4_follows_at_a_distance():
    r = rules_of([(1.8, 0.0, 0.0, 0.3)])
    r.motion = {0: (NOW, 0.0)}
    found, scale = evaluate(r, (0, 0, 0), (5, 0))
    assert 'estop' not in found
    # Gap 1.08 m between the footprints: 40 % of the way from stop to full.
    assert scale == pytest.approx((1.08 - 0.8) / 0.7, abs=0.02)


def test_r6_the_carrying_pair_treats_the_partner_as_no_traffic():
    r = rules_of([(1.0, 0.0, math.pi, 0.0)], [CORRIDOR], mode='carrying')
    found, scale = evaluate(r, (0, 0, 0), (5, 0))
    assert found == {} and scale == 1.0


def test_r7_stops_when_another_robot_is_too_close():
    r = rules_of([(1.2, 0.0, math.pi, 0.0)])
    found, _ = evaluate(r, (0, 0, 0), (5, 0))
    assert 'estop' in found
