# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Test that the clock relay forwards only simulation times it should."""

import pytest
from robot_simulation.clock_relay import ClockThrottle
from robot_simulation.sensor_configuration import SENSOR_ARGUMENTS

STEP = 5_000_000  # the lab's 5 ms physics step


def test_forwards_every_second_step_at_100_hz():
    """A 200 Hz clock thinned to 100 Hz keeps every other step, starting with the first."""
    throttle = ClockThrottle(100.0)
    sent = [k for k in range(20) if throttle.accept(k * STEP)]
    assert sent == list(range(0, 20, 2))


def test_never_forwards_time_early_or_invents_it():
    """Forwarded times are a subset of the input and never run ahead of it."""
    throttle = ClockThrottle(50.0)
    inputs = [k * STEP for k in range(200)]
    sent = [ns for ns in inputs if throttle.accept(ns)]
    assert set(sent) <= set(inputs)
    assert sent == sorted(sent)
    assert all(b - a >= 20_000_000 for a, b in zip(sent, sent[1:]))


def test_stall_and_backward_jump_pass_through_at_once():
    """A long pause forwards the next time; a reset to an earlier time is forwarded."""
    throttle = ClockThrottle(100.0)
    assert throttle.accept(0)
    assert not throttle.accept(STEP)
    assert throttle.accept(500 * STEP)  # long stall, then one step later
    assert throttle.accept(3 * STEP)  # simulation reset
    assert not throttle.accept(4 * STEP)
    assert throttle.accept(3 * STEP)


@pytest.mark.parametrize('rate', [0.0, -1.0, float('nan'), float('inf')])
def test_rejects_non_positive_rates(rate):
    """The relay refuses a rate that cannot be a period."""
    with pytest.raises(ValueError):
        ClockThrottle(rate)


def test_relay_is_off_by_default():
    """Default launch keeps one clock message per Gazebo step, as before."""
    assert SENSOR_ARGUMENTS['clock_rate'][0] == '0'
