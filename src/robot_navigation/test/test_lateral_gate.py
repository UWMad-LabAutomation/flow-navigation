# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

import math
from pathlib import Path

import numpy as np
import pytest
from robot_navigation.lateral_gate import (
    in_zones, is_tight, LateralGate, scan_points, scene_moved, zones_from_layout)
from robot_simulation.layout import load_layout

MILL = (-3.6, -2.224, 1.846, 2.174)


def test_zones_cover_mill_and_every_door_but_not_open_hall():
    worlds = Path(__file__).resolve().parents[2] / 'robot_simulation/worlds'
    zones = zones_from_layout(load_layout(worlds, 'mse_lab_approx'), MILL)
    assert in_zones(-2.6, 0.9, zones)                  # the spawn is in the mill room
    assert in_zones(-1.75, -2.15, zones)               # the lab door
    assert in_zones(-3.7, -5.97, zones)                # room 150 door, a little off centre
    assert in_zones(-12.2, -0.8, zones)                # the double door
    assert not in_zones(-8.0, -8.0, zones)             # open hallway
    assert not in_zones(-1.75, -3.4, zones)            # the hall outside the lab door


def wall(row, columns, rows=40, cols=40):
    grid = np.zeros((rows, cols), np.int8)
    grid[row, columns] = 100
    return grid


def test_tight_only_when_a_lethal_cell_is_within_the_clearance_of_the_body():
    # 5 cm cells, origin 0; robot at (1, 1) facing +x. Body edge is 0.27 m from the centre.
    pose = (1.0, 1.0, 0.0)
    near = wall(int(1.45 / .05), slice(0, 40))         # 0.45 m left: 0.18 m past the body
    far = wall(int(1.70 / .05), slice(0, 40))          # 0.70 m left: 0.43 m past the body
    assert is_tight(near, 40, 40, .05, (0., 0.), pose)
    assert not is_tight(far, 40, 40, .05, (0., 0.), pose)
    assert not is_tight(np.zeros((40, 40), np.int8), 40, 40, .05, (0., 0.), pose)
    # The same wall is behind the body when the robot turns around: still within reach.
    assert is_tight(near, 40, 40, .05, (0., 0.), (1.0, 1.0, math.pi))


def frame(points, pose):
    angles = np.linspace(-0.7, 0.7, 80)
    ranges = np.full(80, np.inf)
    for i, a in enumerate(angles):
        ranges[i] = 3.0                                # a flat arc 3 m away
    cloud = scan_points(ranges, -0.7, 1.4 / 79, pose)
    return np.vstack((cloud, points)) if len(points) else cloud


def test_scene_moved_ignores_a_static_scene_and_sees_a_walker():
    pose = (0., 0., 0.)
    still = frame(np.empty((0, 2)), pose)
    assert not scene_moved(still, pose, still.copy(), pose)
    person = np.array([[1.5, 0.0], [1.5, 0.1], [1.5, -0.1], [1.55, 0.05], [1.55, -0.05],
                       [1.6, 0.0]])
    walker_early = frame(person, pose)
    walker_late = frame(person + [0.0, 0.5], pose)
    assert scene_moved(walker_early, pose, walker_late, pose)


def test_scene_moved_does_not_count_what_one_view_cannot_see():
    # The robot turned: returns outside the earlier view are new to us, not motion.
    before = frame(np.empty((0, 2)), (0., 0., 0.))
    after_pose = (0., 0., math.radians(70))
    after = frame(np.empty((0, 2)), after_pose)
    assert not scene_moved(before, (0., 0., 0.), after, after_pose)


@pytest.fixture
def gate():
    return LateralGate([(0., 0., 2., 2.)])


def test_forward_and_small_nudges_pass_everywhere(gate):
    assert gate.apply(.4, .03, .1, (9., 9., 0.), True, 0.)[:3] == (.4, .03, .1)
    assert gate.apply(.4, 0., .1, None, True, 0.)[:3] == (.4, 0., .1)


def test_sideways_is_allowed_inside_a_zone(gate):
    assert gate.apply(0., .3, 0., (1., 1., 0.), False, 0.) == (0., .3, 0., '')


def test_sideways_outside_zones_is_clipped_to_a_nudge(gate):
    vx, vy, wz, reason = gate.apply(.3, -.3, .2, (9., 9., 0.), False, 99.)
    assert (vx, vy, wz) == (.3, -.05, .2) and reason
    assert gate.apply(0., .3, 0., None, False, 99.)[1] == pytest.approx(.05)


def test_tight_space_waits_for_a_still_scene_then_allows_the_move(gate):
    waiting = gate.apply(.1, .3, .4, (9., 9., 0.), True, 1.0)
    assert waiting[:3] == (0., 0., .4) and waiting[3]      # stops translating, still turns
    assert gate.apply(.1, .3, .4, (9., 9., 0.), True, 1.5) == (.1, .3, .4, '')


def test_rotated_corner_and_inflation():
    """A rotated corner extends beyond the unrotated face, and inflation is not lethal."""
    grid = wall(20, 32)
    pose = (1., 1., math.pi / 4)
    assert is_tight(grid, 40, 40, .05, (0., 0.), pose)
    grid[20, 32] = 99
    assert not is_tight(grid, 40, 40, .05, (0., 0.), pose)


def test_stillness_requires_observations(gate):
    """A gap, clock reversal or empty scan cannot establish a still scene."""
    from unittest.mock import Mock

    from rclpy.clock import ClockType
    from rclpy.time import Time
    from robot_navigation.planar_velocity_limiter import PlanarVelocityLimiter
    from sensor_msgs.msg import LaserScan

    node = Mock(gate=gate, odom_pose=(0., 0., 0.), previous_scan=None, last_warning=0.)
    node._map_pose.return_value = (9., 9., 0.)
    node._tight.return_value = True

    def sample(seconds, distance=1.):
        stamp = Time(seconds=seconds, clock_type=ClockType.ROS_TIME)
        node.get_clock().now.return_value = node.odom_stamp = stamp
        scan = LaserScan(ranges=[distance] * 10)
        scan.header.stamp = stamp.to_msg()
        PlanarVelocityLimiter._on_scan(node, scan)
        return PlanarVelocityLimiter._gate(node, 0., .3, 0.)[1]

    assert [sample(t) for t in (10., 10.5, 11., 11.5)] == [0., 0., 0., .3]
    # A fresh return 0.45 s into a comparison interval keeps the gate open.
    assert sample(11.95) == .3
    node.get_clock().now.return_value = Time(seconds=12.4, clock_type=ClockType.ROS_TIME)
    assert PlanarVelocityLimiter._gate(node, 0., .3, 0.)[1] == 0.
    assert sample(12.5, math.inf) == 0.
    assert sample(13.) == 0.
    assert sample(15.) == 0.
    assert sample(1.) == 0.
