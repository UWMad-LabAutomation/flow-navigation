# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Check AMCL wall selection and obstacle retention in the navigation configuration."""

from collections import deque
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import xml.etree.ElementTree as ET

from geometry_msgs.msg import Transform
from nav_msgs.msg import OccupancyGrid
import pytest
from rclpy.time import Time
from robot_navigation.localization_scan import LocalizationScan, WallMap, without_hits
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformException
import yaml


PACKAGE = Path(__file__).resolve().parents[1]


def scene():
    """Place a mapped wall 2 m ahead of a scan origin and a closer unmapped hit."""
    grid = OccupancyGrid()
    grid.info.width = grid.info.height = 60
    grid.info.resolution = 0.05
    grid.info.origin.orientation.w = 1.0
    grid.data = [0] * 3600
    for row in range(60):
        grid.data[row * 60 + 50] = 100
    scan = LaserScan()
    scan.header.frame_id = 'camera_scan_frame'
    scan.header.stamp.sec = 17
    scan.range_min, scan.range_max = 0.25, 6.0
    scan.angle_min, scan.angle_increment = -0.04, 0.01
    scan.ranges = [2.0, 0.7, 2.0, math.nan, math.inf, 7.0, 0.05, 2.0, 2.0]
    transform = Transform()
    transform.translation.x, transform.translation.y = 0.525, 1.525
    transform.rotation.w = 1.0
    return grid, scan, transform


def test_unmapped_object_only_excluded_for_amcl():
    """Neither the input scan nor the projection metadata may be mutated."""
    grid, scan, transform = scene()
    gated = WallMap(grid, 0.15).gate(scan, transform, 4)
    assert gated.header == scan.header
    assert gated.angle_min == scan.angle_min
    assert gated.angle_increment == scan.angle_increment
    assert scan.ranges[1] == pytest.approx(0.7)
    assert math.isnan(scan.ranges[3])
    assert list(gated.ranges) == [2.0, math.inf, 2.0] + [math.inf] * 4 + [2.0, 2.0]


def test_weak_support_and_bootstrap_keep_timestamp_without_hits():
    """Predict from odometry if there are too few observed wall endpoints."""
    grid, scan, transform = scene()
    for result in [without_hits(scan), WallMap(grid, 0.15).gate(scan, transform, 5)]:
        assert result.header == scan.header
        assert len(result.ranges) == len(scan.ranges)
        assert all(math.isinf(v) for v in result.ranges)


def test_map_origin_rotation_and_bounds():
    """A rotated map and transformed sensor should select the same endpoints."""
    grid, scan, transform = scene()
    grid.info.origin.position.x = 4.0
    for q in (grid.info.origin.orientation, transform.rotation):
        q.z = q.w = math.sqrt(0.5)
    transform.translation.x, transform.translation.y = 4 - 1.525, 0.525
    grid.data[30 * 60 + 49] = -1
    walls = WallMap(grid, 0.15)
    assert walls.gate(scan, transform, 4).ranges[0] == 2.0
    assert not walls.matches(2.475, 1.525)
    assert not walls.matches(-0.01, 1.525)
    assert not walls.matches(2.525, 3.01)
    assert not walls.matches(2.325, 1.525)


def test_wall_disk_and_map_replacement():
    """Include the metric boundary and exclude diagonals, unknowns and wraparound."""
    grid, scan, _ = scene()
    grid.data[0] = 65
    grid.data[1] = -1
    grid.data[59] = 64
    node = SimpleNamespace(pending=deque([scan]), tolerance=.15)
    LocalizationScan.on_map(node, grid)
    assert not node.pending
    assert node.walls.matches(.175, .025)
    assert not node.walls.matches(.175, .075)
    assert not node.walls.matches(.075, .025)
    assert not node.walls.matches(2.975, .025)
    replacement, _, _ = scene()
    LocalizationScan.on_map(node, replacement)
    assert not node.walls.matches(.175, .025)


def test_obstacle_sources_and_recovery():
    """Protect unfiltered observations and prevent blind full-map clearing."""
    params = yaml.safe_load((PACKAGE / 'config/nav2_flow_params.yaml').read_text())
    for key in ['local_costmap', 'global_costmap']:
        source = params[key][key]['ros__parameters']['obstacle_layer']['scan']
        assert source['topic'] == '/scan'
        assert source['marking'] and source['clearing'] and not source['inf_is_valid']
    assert params['collision_monitor']['ros__parameters']['scan']['topic'] == 'scan'
    for tree in ('navigate_holonomic', 'navigate_through_poses_holonomic'):
        root = ET.parse(PACKAGE / 'behavior_trees' / (tree + '.xml'))
        assert not any(node.tag.startswith('Clear') for node in root.iter())
        assert [n.get('number_of_retries') for n in root.iter('RecoveryNode')] == ['2']
        assert root.find('.//RoundRobin/Wait') is not None
        assert root.find('.//RoundRobin/Sequence/BackUp') is not None


def test_transform_wait_and_stale_scan_drop():
    """Wait for the original TF stamp, then fall back to prediction or drop stale input."""
    grid, scan, transform = scene()
    grid.header.frame_id = 'map'
    clock = Mock()
    node = SimpleNamespace(
        pending=deque([scan]), get_clock=lambda: clock, buffer=Mock(), publisher=Mock(),
        walls=WallMap(grid, 0.15), min_hits=4)
    lookup = node.buffer.lookup_transform
    lookup.side_effect = TransformException('TF pending')
    clock.now.return_value = Time.from_msg(scan.header.stamp)
    LocalizationScan.drain(node)
    lookup.assert_called_once_with('map', 'camera_scan_frame', Time.from_msg(scan.header.stamp))
    assert node.pending
    node.publisher.publish.assert_not_called()

    lookup.side_effect = None
    lookup.return_value = SimpleNamespace(transform=transform)
    LocalizationScan.drain(node)
    assert not node.pending
    assert node.publisher.publish.call_args.args[0].ranges[0] == 2.0

    lookup.side_effect = TransformException('TF missing')
    node.pending.append(scan)
    stamp = scan.header.stamp
    stamp_type = Time.from_msg(stamp).clock_type
    clock.now.return_value = Time(seconds=17.15, clock_type=stamp_type)
    LocalizationScan.drain(node)
    assert not node.pending
    assert all(math.isinf(r) for r in node.publisher.publish.call_args.args[0].ranges)

    node.pending.append(scan)
    clock.now.return_value = Time(seconds=17.4, clock_type=stamp_type)
    LocalizationScan.drain(node)
    assert not node.pending
    assert node.publisher.publish.call_count == 2
