# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Test the ROS-free bringup core: protocol, watchdogs, config and rail adapter."""

import math

import pytest
from robot_bringup.config import ConfigError, REQUIRED, validate
from robot_bringup.protocol import decode, encode, ProtocolError
from robot_bringup.rail_adapter import RailAdapter, RailRefusal, to_i2rt, to_joint
from robot_bringup.watchdog import command_fault, LinkSilence, StaleCommand

GOOD = {
    'host': 'x', 'port': 1, 'i2rt_commit': 'abc', 'server_max_linear': 1.0,
    'server_max_angular': 3.0, 'server_max_linear_accel': 0.8,
    'server_max_angular_accel': 3.0, 'axis_signs': [1, 1, 1], 'rail_zero_offset': 0.75,
    'rail_stroke': 1.0, 'odom_covariance': [0.1], 'start_pose': [0, 0, 0],
    'latency': 0.1, 'cmd_timeout': 0.2, 'bridge_silence': 0.15, 'link_silence': 0.5,
    'localization_mode': 'amcl'}


def test_protocol_round_trip():
    """Encoded messages decode to the same values."""
    assert decode(encode('CMD', 0.1, -0.2, 0.3, 0.0)) == ('CMD', (0.1, -0.2, 0.3, 0.0))
    assert decode(encode('FAULT', 'caster_stall')) == ('FAULT', ('caster_stall',))
    assert decode(encode('HB')) == ('HB', ())


@pytest.mark.parametrize('line', ['', 'CMD 1 2', 'NOPE', 'CMD a b c d', 'CMD nan 0 0 0',
                                  'CMD inf 0 0 0'])
def test_protocol_rejects_bad_lines(line):
    """Malformed, unknown and non-finite lines never decode."""
    with pytest.raises(ProtocolError):
        decode(line)


def test_protocol_refuses_to_encode_non_finite():
    """A NaN command cannot be put on the wire."""
    with pytest.raises(ProtocolError):
        encode('CMD', math.nan, 0, 0, 0)


def test_l1_stale_command_zeroes():
    """L1 alone: no command, or an old one, means zero."""
    layer = StaleCommand(0.2)
    assert layer.must_zero(0.0)
    layer.feed(1.0)
    assert not layer.must_zero(1.15)
    assert layer.must_zero(1.21)


def test_l2_link_silence_latches_until_reset():
    """L2 alone: a silent link latches and stays zero after the link returns."""
    layer = LinkSilence(0.5, latch=True)
    layer.feed(0.0)
    assert not layer.must_zero(0.4)
    assert layer.must_zero(0.6)
    layer.feed(0.7)
    assert layer.must_zero(0.8)
    layer.reset(0.9)
    assert not layer.must_zero(1.0)


def test_l3_bridge_silence_recovers_without_latch():
    """L3 alone: zero while the bridge is silent, normal again on return."""
    layer = LinkSilence(0.15)
    layer.feed(0.0)
    assert layer.must_zero(0.2)
    layer.feed(0.3)
    assert not layer.must_zero(0.35)


def test_command_faults():
    """Non-finite and over-limit commands are faults."""
    assert command_fault((0.1, 0.1, 0.1), (0.45, 0.8)) == ''
    assert command_fault((math.nan, 0, 0), (0.45, 0.8)) == 'non_finite_command'
    assert command_fault((0.4, 0.4, 0), (0.45, 0.8)) == 'over_limit_command'
    assert command_fault((0, 0, 1.0), (0.45, 0.8)) == 'over_limit_command'


def test_config_accepts_complete_file():
    """A complete config validates."""
    assert validate(dict(GOOD)) == GOOD


@pytest.mark.parametrize('key', sorted(REQUIRED))
def test_config_missing_value_stops_startup(key):
    """Every hardware value is required and named in the error."""
    data = dict(GOOD)
    del data[key]
    with pytest.raises(ConfigError, match=key):
        validate(data)


def test_config_rejects_bad_values():
    """Axis signs, mode and stroke are range checked."""
    for patch in ({'axis_signs': [1, 2, 1]}, {'localization_mode': 'x'}, {'rail_stroke': 0}):
        with pytest.raises(ConfigError):
            validate({**GOOD, **patch})


def test_rail_offset_conversion():
    """Repo joint is i2rt position minus the offset, both directions."""
    assert to_joint(0.75, 0.75) == 0.0
    assert to_joint(0.3309, 0.75) == pytest.approx(-0.4191)
    assert to_i2rt(-0.4191, 0.75) == pytest.approx(0.3309)


def test_rail_refusals():
    """Unhomed, unknown clearance and out-of-stroke targets are refused."""
    rail = RailAdapter(0.75, 1.0)
    with pytest.raises(RailRefusal):
        rail.check_target(0.5, True)
    rail.homed = True
    with pytest.raises(RailRefusal):
        rail.check_target(0.5, None)
    with pytest.raises(RailRefusal):
        rail.check_target(1.2, True)
    rail.check_target(0.5, True)


def test_rail_velocity_caps_and_stops():
    """Velocity is capped at 0.10 m/s, zero at limits, stale, or on target."""
    rail = RailAdapter(0.75, 1.0)
    state = {'stroke_clear': True, 'top_limit': False, 'bottom_limit': False, 'fresh': True}
    assert rail.velocity(0.1, 0.9, **state) == 0.0
    rail.homed = True
    assert rail.velocity(0.1, 0.9, **state) == 0.10
    assert rail.velocity(0.9, 0.1, **state) == -0.10
    assert rail.velocity(0.5, 0.502, **state) == 0.0
    for patch in ({'top_limit': True}, {'fresh': False}, {'stroke_clear': None},
                  {'stroke_clear': False}, {'bottom_limit': None}):
        assert rail.velocity(0.1, 0.9, **{**state, **patch}) == 0.0
    assert rail.velocity(0.9, 0.1, **dict(state, bottom_limit=True)) == 0.0
    for invalid in (math.nan, math.inf, -0.1, 1.2, None):
        assert rail.velocity(invalid, 0.5, **state) == 0.0
        assert rail.velocity(0.1, invalid, **state) == 0.0


def test_bad_config_cannot_disable_guards():
    """Reject missing structure, nonfinite values and invalid bounds."""
    for key, value in [('port', True), ('port', 65536), ('host', ' '), ('rail_stroke', math.nan),
                       ('start_pose', [0]), ('odom_covariance', []), ('cmd_timeout', 0),
                       ('axis_signs', [True, 1, 1]), ('server_max_linear', math.inf)]:
        with pytest.raises(ConfigError, match=key):
            validate(dict(GOOD, **{key: value}))
    with pytest.raises(ConfigError):
        validate(['bad'])


def test_watchdog_clock_reset_and_silent_reset():
    """Clock reversal and human reset cannot manufacture a fresh message."""
    for guard in (StaleCommand(.2), LinkSilence(.2)):
        guard.feed(5.)
        assert guard.must_zero(4.)
        assert guard.must_zero(math.nan)
    link = LinkSilence(.2, latch=True)
    link.feed(1.)
    assert link.must_zero(2.)
    link.reset(2.)
    assert link.must_zero(2.)
    assert command_fault((0, 0, 0), (math.nan, 1))


@pytest.mark.parametrize('token', ['a\rb', 'a\tb', 'a\nb', 'é', ''])
def test_fault_token(token):
    """Fault reasons must fit a single ASCII token."""
    with pytest.raises(ProtocolError):
        encode('FAULT', token)
    with pytest.raises(ProtocolError):
        decode('FAULT ' + token)
