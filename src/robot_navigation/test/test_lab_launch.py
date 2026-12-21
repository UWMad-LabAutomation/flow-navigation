# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Check simulation launch defaults and localization ownership without starting nodes."""

import math
from pathlib import Path
import runpy

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
import pytest


LAUNCH = Path(__file__).resolve().parents[1] / 'launch'


def test_lab_launch_defaults(monkeypatch, tmp_path):
    """Keep the interactive simulation profile and software GL local to this launch."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    monkeypatch.setenv('LIBGL_ALWAYS_SOFTWARE', '0')
    script = LAUNCH / 'lab_sim.py'
    launch = runpy.run_path(str(script))['generate_launch_description']()
    context = LaunchContext()
    for action in launch.entities:
        if isinstance(action, (DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable)):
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


@pytest.mark.parametrize('slam', ['false', 'true'])
def test_localization_ownership(slam, monkeypatch, tmp_path):
    """Start either the static localization pipeline or SLAM, with the same Nav2 servers."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    context = LaunchContext()
    context.launch_configurations.update(map='test.yaml', slam=slam)
    launch = runpy.run_path(str(LAUNCH / 'navigation_launch.py'))['generate_launch_description']()
    executables = []
    for action in launch.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
        elif isinstance(action, OpaqueFunction):
            executables.extend(node.node_executable for node in action.execute(context))
    localization = (['async_slam_toolbox_node'] if slam == 'true'
                    else ['map_server', 'localization_scan', 'amcl'])
    assert executables == localization + [
        'lifecycle_manager', 'controller_server', 'planner_server']
