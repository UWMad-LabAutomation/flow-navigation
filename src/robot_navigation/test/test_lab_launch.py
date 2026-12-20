# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Check that the lab launch can be used directly from an installed workspace."""

import math
from pathlib import Path
import runpy

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
import pytest


def test_lab_launch_defaults(monkeypatch, tmp_path):
    """Keep the interactive simulation profile and software GL local to this launch."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    monkeypatch.setenv('LIBGL_ALWAYS_SOFTWARE', '0')
    script = Path(__file__).resolve().parents[1] / 'launch/lab_sim.py'
    launch = runpy.run_path(str(script))['generate_launch_description']()
    context = LaunchContext()
    for action in launch.entities:
        if isinstance(action, (DeclareLaunchArgument, SetEnvironmentVariable)):
            action.execute(context)
    args = context.launch_configurations
    assert context.environment['LIBGL_ALWAYS_SOFTWARE'] == '1'
    for name, value in {
            'planner': 'omni', 'slam': 'false', 'hallway': 'true', 'map': '', 'layers': 'true',
            'camera_fps': '10', 'use_imu': 'true', 'gui': 'true', 'use_rviz': 'true',
            'full_collisions': 'false', 'show_ceiling': 'false'}.items():
        assert args[name] == value
    assert float(args['spawn_x']) == pytest.approx(-2.6)
    assert float(args['spawn_y']) == pytest.approx(.9)
    assert float(args['spawn_yaw']) == pytest.approx(-math.pi / 2)
