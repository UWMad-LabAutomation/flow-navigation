# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Deterministic swerve checks for the optional server environment."""

import math
from pathlib import Path

import pytest

pytest.importorskip('ruckig', reason='run with .venv/swerve/bin/python')
from robot_simulation.swerve import load_profile, Rail, Swerve, ZERO  # noqa: E402

CONFIG = Path(__file__).resolve().parents[1] / 'config/swerve.yaml'


@pytest.mark.parametrize('profile,seconds', [('shipped_launch', .625), ('class_defaults', 2.)])
@pytest.mark.parametrize('drop', [False, True])
def test_stop(profile, seconds, drop):
    """Recover pure +x from joint rates and stop after the exact ramp plus any timeout."""
    sim = Swerve(load_profile(CONFIG, profile))
    for tick in range(440):
        if tick % 4 == 0:
            sim.command((.5, 0., 0.))
        sim.step()
    assert sim.body == pytest.approx((.5, 0., 0.))
    assert sim.pose[1:] == pytest.approx((0., 0.))
    sim.command((.5, 0., 0.) if drop else ZERO)
    for _ in range(round((seconds + (.25 if drop else 0.)) / sim.dt) - 1):
        sim.step()
    assert sim.body[0] > 1e-4
    sim.step()
    assert sim.body == pytest.approx(ZERO)
    stopped = sim.pose
    sim.step()
    assert sim.pose == pytest.approx(stopped)


def test_fixed_steps_and_frames():
    """Resolve a local command at receipt and handle fractional, paused and reversed clock."""
    sim = Swerve(load_profile(CONFIG))
    sim.pose = (0., 0., math.pi/2)
    sim.command((.4, 0., 0.))
    assert sim.inp.target_velocity == pytest.approx((0., .4, 0.))
    assert sim.advance(0) == sim.advance(4_999_999) == 0
    assert sim.advance(75_000_000) == 15
    assert sim.advance(75_000_000) == 0
    assert sim.world == pytest.approx((0., .06, 0.))
    sim.command((.4, 0., 0.), 'global')
    assert sim.inp.target_velocity == pytest.approx((.4, 0., 0.))
    sim.advance(0)
    assert sim.body == ZERO and sim.tick == 0


def test_flip_and_encoder_feedback():
    """The runaway brake sees steering rate. Odometry uses measured joint velocities."""
    config = load_profile(CONFIG)
    config['faults']['scale_error'] = .1
    sim = Swerve(config)
    sim.command((.4, .2, .1))
    for _ in range(10):
        sim.step()
    assert sim.world == pytest.approx([1.1*v for v in sim.out.new_velocity], abs=1e-5)
    assert sim.body == pytest.approx([1.1*v for v in sim.achieved])
    sim.casters.steer_rate[0] = -13.
    sim.step()
    assert sim.braking and tuple(sim.inp.target_velocity) == ZERO


def test_homing_limits_and_rail_timeout():
    """Home in a clear fixture, then verify independent rail loss and hard end stops."""
    rail = Rail(.1, .05, .1)
    with pytest.raises(ValueError):
        rail.home(clear=None)
    rail.home(clear=True)
    for _ in range(11):
        rail.step(.05, False)
    assert rail.homing == -1
    for _ in range(22):
        rail.step(.05, False)
    assert rail.position == rail.velocity == rail.homing == 0
    sim = Swerve(load_profile(CONFIG))
    sim.command((0., 0., 0., .5))
    for _ in range(80):
        sim.command(ZERO)
        sim.step()
    assert sim.rail.position == pytest.approx(.025)
    assert sim.rail.velocity == 0
