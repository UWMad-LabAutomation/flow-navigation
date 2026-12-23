# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Test rail motion limits, lift-aware clearance and dock configuration."""

import math
from pathlib import Path
import threading
import time
from unittest.mock import Mock

from geometry_msgs.msg import TransformStamped
import pytest
from rclpy.action import GoalResponse
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from robot_navigation.dock_manager import DockManager
from robot_navigation.rail_clearance import RailClearance
from robot_navigation.rail_controller import RailController
from robot_navigation.rail_motion import RailProfile
from robot_navigation.rail_navigation import dock_error, load_docks, map_pose, MODE_QOS
from tf2_ros import TransformException


NAV = Path(__file__).resolve().parents[1]


def test_monitor_startup_waits_for_cloud_sources():
    """Do not latch a rejected update just because the service came up before Nav2."""
    rail = Mock(monitor={'arm': (1., 1.3)}, zero=.75, monitor_q=None, monitor_probe=None,
                monitor_futures=[], monitor_ok=True, monitor_lock=threading.Lock())
    rail._sync_monitor_locked = lambda *a: RailController._sync_monitor_locked(rail, *a)
    probe = rail.monitor_client.list_parameters.return_value
    probe.exception.return_value = None
    probe.done.return_value = True
    probe.result.return_value.result.names = ['arm.min_height']
    sync = RailController._sync_monitor
    assert not sync(rail, .75)
    assert not sync(rail, .75, force=True)
    rail.monitor_client.set_parameters.assert_not_called()
    probe.result.return_value.result.names.append('arm.max_height')
    assert not sync(rail, .75)
    assert sync(rail, .75)
    rail.monitor_client.set_parameters.assert_called_once()
    # Rejection after configuration must still fail closed.
    future = rail.monitor_client.set_parameters.return_value
    future.done.return_value = False
    assert not sync(rail, .75, force=True)
    future.done.return_value = True
    future.exception.return_value = None
    future.result.return_value.results = [Mock(successful=False)]
    assert not sync(rail, .75)
    assert not rail.monitor_ok


def run(profile, dt=.05, limit=120.):
    """Step a profile to rest and return peak speed, peak acceleration and duration."""
    peak = accel = t = 0.
    last = profile.velocity
    while not profile.done and t < limit:
        profile.step(dt)
        peak = max(peak, abs(profile.velocity))
        accel = max(accel, abs(profile.velocity - last) / dt)
        last, t = profile.velocity, t + dt
    return peak, accel, t


def test_profile_respects_speed_and_acceleration_limits():
    """The full stroke must never exceed 0.10 m/s or the acceleration limit."""
    profile = RailProfile(0., .10, .05)
    profile.go(1.0)
    peak, accel, duration = run(profile)
    assert peak == pytest.approx(.10, abs=1e-9)
    assert accel <= .05 + 1e-9
    assert profile.position == pytest.approx(1.0)
    assert 10 < duration < 13  # ramp up and down plus cruise


def test_short_move_and_speed_scale_and_stop():
    """Short moves stay below the limit, the scale lowers it, and stop decelerates smoothly."""
    short = RailProfile(.75, .10, .05)
    short.go(.88)
    peak, _, _ = run(short)
    assert peak < .10
    assert short.position == pytest.approx(.88)
    slow = RailProfile(0., .10, .05)
    slow.go(.5, .5)
    assert run(slow)[0] == pytest.approx(.05, abs=1e-9)
    moving = RailProfile(0., .10, .05)
    moving.go(1.0)
    for _ in range(100):
        moving.step(.05)
    moving.stop()
    _, accel, _ = run(moving)
    assert accel <= .05 + 1e-9
    assert 0 < moving.position < 1.0
    with pytest.raises(ValueError):
        RailProfile(0., 0., .05)


def write_map(path, sign_z):
    """Write a 4 x 4 m lab with a rail-height sign over the origin."""
    cells = ' '.join('0' for _ in range(80 * 80))
    path.write_text(
        '80 80 -2 -2 2 -0.75 0.25\n'
        'Base 0 0 .29 .29 0 .35 0 1\n'
        'bench 1.0 0 .1 .1 0 .3\n'
        f'Rail 0 0 .2 .3 1.1 1.3 1 1\nsign 0 0 .4 .4 {sign_z} {sign_z + .1}\n{cells}\n')


def test_clearance_follows_lift_and_sweep(tmp_path):
    """A sign above the carried rail blocks only the heights that reach it."""
    write_map(tmp_path / 'map.txt', 1.5)
    clear = RailClearance(tmp_path / 'map.txt')
    assert clear.blocked(0, 0, 0, 0.) is None
    assert clear.blocked(0, 0, 0, .15) is None
    assert 'Rail intersects sign' == clear.blocked(0, 0, 0, .25)
    assert clear.blocked(0, 0, 0, -.75) is None
    assert 'sign' in clear.rail_sweep_blocked(0, 0, 0)
    # Stroke positions: the exported pose is 0.75 m up.
    assert clear.rail_sweep_blocked(0, 0, 0, .2, .9, position_at_zero=.75) is None
    assert 'sign' in clear.rail_sweep_blocked(0, 0, 0, .75, 1.0, position_at_zero=.75)
    assert clear.rail_sweep_blocked(1.5, 0, 0) is None
    assert 'Base intersects bench' == clear.blocked(.85, 0, 0, 0.)
    assert 'outside map' in clear.blocked(1.95, 0, 0, 0.)
    assert 'non-finite' in clear.blocked(math.nan, 0, 0, 0.)


def test_clearance_keeps_first_matching_name(tmp_path):
    """Preserve file order after excluding a box above the current sweep."""
    path = tmp_path / 'map.txt'
    path.write_text(
        '40 40 -1 -1 1 -0.75 0.25\n'
        'Rail 0 0 .2 .3 1.1 1.3 1 3\n'
        'high 0 0 .2 .2 1.5 1.6\n'
        'middle 0 0 .2 .2 1.2 1.3\n'
        'low 0 0 .2 .2 1.1 1.2\n' + '0 ' * 1600)
    clear = RailClearance(path)
    assert clear.blocked(0, 0, .6, 0.) == 'Rail intersects middle'
    assert clear.blocked(0, 0, .6, 0., .25) == 'Rail intersects high'


def test_clearance_live_obstacles(tmp_path):
    """Lethal cells over free map block at every height, but not over mapped walls."""
    write_map(tmp_path / 'map.txt', 3.0)
    clear = RailClearance(tmp_path / 'map.txt')
    lethal = [[False] * 80 for _ in range(80)]
    lethal[40][50] = True  # x = 0.525, y = 0.025
    clear.set_live(lethal)
    assert clear.blocked(.5, 0, 0, 0.) is not None
    assert clear.blocked(-.5, 0, 0, 0.) is None
    with pytest.raises(ValueError):
        clear.set_live([[False]])


def test_dock_configuration_and_error():
    """Docks load with tolerances and report wrapped yaw error."""
    docks = load_docks(NAV / 'config/lab_docks.yaml')
    center = docks['mill_center']
    assert center['position_tolerance'] == pytest.approx(.065)
    pose = (center['x'] + .03, center['y'] - .04, center['yaw'] + 2 * math.pi + .02)
    error, yaw = dock_error(center, pose)
    assert error == pytest.approx(.05)
    assert yaw == pytest.approx(.02)


def test_localization_spread_rejects_invalid_variance():
    """Negative or missing covariance must look uncertain, never raise."""
    from robot_navigation.mode_manager import spread
    assert spread(.04) == pytest.approx(.2)
    assert spread(-3.7e-14) == 0
    assert spread(-.01) == math.inf
    assert spread(math.nan) == math.inf


def test_dock_transit_and_drop_heights():
    """All four shortcuts share the raised transit default and a 0.88 m final height."""
    docks = load_docks(NAV / 'config/lab_docks.yaml')
    for name in ('dock1', 'dock2', 'dock3', 'dock4'):
        assert docks[name]['rail_height_m'] == pytest.approx(.88)
        assert 'transit_height_m' not in docks[name]
        assert 'rail_range' not in docks[name]
    assert 'rail_height_m' not in docks['mill_center']


@pytest.mark.parametrize('name, capture', [
    ('dock2', (-1.070036, -.004987, -.028640)),
    ('dock3', (.035411, .905772, -1.562421)),
])
def test_adjusted_mill_dock(name, capture):
    """Keep the wheel and rear approaches near the measured simulation locations."""
    dock = load_docks(NAV / 'config/lab_docks.yaml')[name]
    distance, yaw = dock_error(dock, capture)
    assert distance <= .12
    assert yaw <= dock['yaw_tolerance']


def test_map_pose():
    """Honor configured frames and report missing TF without substituting a pose."""
    node = Mock()
    node.get_parameter.side_effect = lambda name: Mock(value='custom_' + name)
    stamped = TransformStamped()
    node.get_clock.return_value.now.return_value = Time.from_msg(stamped.header.stamp)
    transform = stamped.transform
    transform.translation.x, transform.translation.y = 1.0, -2.0
    transform.rotation.z = transform.rotation.w = math.sqrt(.5)
    lookup = node.tf.lookup_transform
    lookup.return_value = stamped
    pose, reason = map_pose(node)
    assert not reason and pose == pytest.approx((1., -2., math.pi / 2))
    target, source, stamp = lookup.call_args.args
    assert (target, source, stamp.nanoseconds) == ('custom_map_frame', 'custom_base_frame', 0)
    node.get_clock.return_value.now.return_value += Duration(seconds=1.)
    assert map_pose(node)[0] is None
    lookup.side_effect = TransformException('unavailable')
    assert map_pose(node) == (None, 'no map pose: unavailable')


def test_mode_qos():
    """Deliver the most recent mode reliably to late subscribers using transient local QoS."""
    assert MODE_QOS.depth == 1
    assert MODE_QOS.durability == DurabilityPolicy.TRANSIENT_LOCAL
    assert MODE_QOS.reliability == ReliabilityPolicy.RELIABLE


def test_monitor_sync_is_serialised_across_threads():
    """The timer and the action thread must never probe the monitor at once."""
    rail = Mock(monitor={'arm': (1., 1.3)}, monitor_lock=threading.Lock())
    inside, overlaps = [0], []

    def locked(position, force):
        inside[0] += 1
        overlaps.append(inside[0] > 1)
        time.sleep(0.002)
        inside[0] -= 1
        return True

    rail._sync_monitor_locked = locked

    def hammer():
        for _ in range(10):
            RailController._sync_monitor(rail, .75)

    threads = [threading.Thread(target=hammer) for _ in range(4)]
    [t.start() for t in threads]
    [t.join() for t in threads]
    assert len(overlaps) == 40 and not any(overlaps)


def test_goal_reserved_before_execution():
    """Only one validated request may reach each reentrant action server."""
    goal = Mock(dock='dock1', position_m=.5, speed_scale=1., rail_position_m=.5)
    for server in (RailController, DockManager):
        node = Mock(goal_lock=threading.Lock(), offset=0., stroke=1., margin=.01,
                    docks={'dock1': {}})
        node._transit.return_value = None
        assert server._goal(node, goal) == GoalResponse.ACCEPT
        assert server._goal(node, goal) == GoalResponse.REJECT
        server._execute(node, Mock())
        assert server._goal(node, goal) == GoalResponse.ACCEPT


def test_rail_requires_current_costmap():
    """A missing, stale or future map cannot establish clear travel."""
    rail = Mock(timeout=1.)
    rail._now.return_value = 10.
    for rail.costmap_time in (None, 9., 11.):
        assert RailController._travel_blocked(rail, .5, .7) == 'no current local costmap'
    rail.clearance.rail_sweep_blocked.assert_not_called()
