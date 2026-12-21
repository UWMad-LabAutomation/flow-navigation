# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Check simulation launch defaults and localization ownership without starting nodes."""

import math
from pathlib import Path
import runpy

from launch import LaunchContext
from launch.actions import (
    DeclareLaunchArgument, GroupAction, OpaqueFunction, SetEnvironmentVariable,
)
from launch_ros.actions import Node
import pytest


LAUNCH = Path(__file__).resolve().parents[1] / 'launch'
LAB_URDF = (
    Path(__file__).resolve().parents[2]
    / 'robot_simulation/worlds/lab_twin/stanat_ta315_2hi.urdf'
)


def _execute_lab_actions(context, *, run_launch_lab=False):
    """Execute lab_sim launch declarations and optionally _launch_lab."""
    launch = runpy.run_path(str(LAUNCH / 'lab_sim.py'))['generate_launch_description']()
    returned = []
    for action in launch.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
        elif isinstance(action, OpaqueFunction):
            if not run_launch_lab and action._OpaqueFunction__function.__name__ == '_launch_lab':
                continue
            for item in action.execute(context) or []:
                if isinstance(item, SetEnvironmentVariable):
                    item.execute(context)
                returned.append(item)
    return returned


def _rviz_additional_env(context):
    """Evaluate navigation_launch.py RViz graphics environment in the given context."""
    launch = runpy.run_path(str(LAUNCH / 'navigation_launch.py'))['generate_launch_description']()
    for action in launch.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    for action in launch.entities:
        if isinstance(action, GroupAction):
            for sub in action.get_sub_entities():
                if isinstance(sub, OpaqueFunction):
                    nodes = [n for n in sub.execute(context) if isinstance(n, Node)]
                    assert len(nodes) == 1
                    return {
                        k[0].text: v[0].text
                        for k, v in (nodes[0].additional_env or [])
                    }
    raise AssertionError('RViz GroupAction not found in navigation_launch.py')


@pytest.fixture
def wsl_gpu(monkeypatch):
    """Represent a WSL host with /dev/dxg and the Mesa D3D12 DRI driver."""
    monkeypatch.setattr('platform.release', lambda: '6.6.87.2-microsoft-standard-WSL2')
    monkeypatch.setattr(Path, 'exists', lambda self: True)
    monkeypatch.setattr(Path, 'is_file', lambda self: True)


def test_lab_launch_defaults(monkeypatch, tmp_path):
    """Default lab launch must not force software GL and must preserve shell overrides."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    monkeypatch.delenv('LIBGL_ALWAYS_SOFTWARE', raising=False)
    context = LaunchContext()
    _execute_lab_actions(context, run_launch_lab=False)
    args = context.launch_configurations
    assert args['software_gl'] == 'auto'
    assert 'LIBGL_ALWAYS_SOFTWARE' not in context.environment
    for name, value in {
            'planner': 'omni', 'slam': 'false', 'hallway': 'true', 'map': '', 'layers': 'true',
            'camera_fps': '10', 'camera_batch': 'true',
            'use_imu': 'true', 'gui': 'true', 'use_rviz': 'true',
            'robot_model': 'auto', 'full_collisions': 'false', 'show_ceiling': 'false'}.items():
        assert args[name] == value
    assert float(args['spawn_x']) == pytest.approx(-2.6)
    assert float(args['spawn_y']) == pytest.approx(.9)
    assert float(args['spawn_yaw']) == pytest.approx(-math.pi / 2)


def test_lab_software_gl_modes(monkeypatch, tmp_path):
    """Auto preserves explicit shell LIBGL_ALWAYS_SOFTWARE; 1 and 0 apply explicit choice."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))

    monkeypatch.setenv('LIBGL_ALWAYS_SOFTWARE', '1')
    ctx_auto_sw = LaunchContext()
    _execute_lab_actions(ctx_auto_sw, run_launch_lab=False)
    assert ctx_auto_sw.environment['LIBGL_ALWAYS_SOFTWARE'] == '1'

    monkeypatch.setenv('GALLIUM_DRIVER', 'd3d12')
    monkeypatch.setenv('MESA_LOADER_DRIVER_OVERRIDE', 'd3d12')
    monkeypatch.delenv('LIBGL_ALWAYS_SOFTWARE', raising=False)
    ctx_force_sw = LaunchContext()
    ctx_force_sw.launch_configurations['software_gl'] = '1'
    _execute_lab_actions(ctx_force_sw, run_launch_lab=False)
    assert ctx_force_sw.environment['LIBGL_ALWAYS_SOFTWARE'] == '1'
    assert 'GALLIUM_DRIVER' not in ctx_force_sw.environment
    assert 'MESA_LOADER_DRIVER_OVERRIDE' not in ctx_force_sw.environment

    ctx_force_gpu = LaunchContext()
    ctx_force_gpu.launch_configurations['software_gl'] = '0'
    _execute_lab_actions(ctx_force_gpu, run_launch_lab=False)
    assert ctx_force_gpu.environment['LIBGL_ALWAYS_SOFTWARE'] == '0'


@pytest.mark.skipif(not LAB_URDF.is_file(), reason='Private lab not imported')
@pytest.mark.parametrize('layers', ['true', 'false'])
def test_lab_launch_with_imported_assets(monkeypatch, tmp_path, layers):
    """Execute full _launch_lab when private rolling-mill assets are present."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    monkeypatch.delenv('LIBGL_ALWAYS_SOFTWARE', raising=False)
    context = LaunchContext()
    context.launch_configurations['layers'] = layers
    returned = _execute_lab_actions(context, run_launch_lab=True)
    args = dict(returned[-1].launch_arguments)
    assert args['camera_batch'].perform(context) == 'true'
    if 'height_params.yaml' in args.get('params_file', ''):
        assert layers == 'true'
        assert Path(args['controller_overrides']).name == 'nav2_lab_omni.yaml'
    else:
        assert 'controller_overrides' not in args


def test_navigation_rviz_resolves_graphics_at_execution_time(wsl_gpu, monkeypatch, tmp_path):
    """Resolve RViz D3D12 vs software vs native-Linux env from LaunchContext at runtime."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    for key in ('LIBGL_ALWAYS_SOFTWARE', 'GALLIUM_DRIVER', 'MESA_LOADER_DRIVER_OVERRIDE'):
        monkeypatch.delenv(key, raising=False)

    ctx_gpu = LaunchContext()
    ctx_gpu.launch_configurations.update(map='test.yaml', gui='false', use_rviz='true')
    assert _rviz_additional_env(ctx_gpu) == {
        'MESA_LOADER_DRIVER_OVERRIDE': 'd3d12', 'GALLIUM_DRIVER': 'd3d12'}

    ctx_sw = LaunchContext()
    ctx_sw.launch_configurations.update(map='test.yaml', use_rviz='true')
    SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1').execute(ctx_sw)
    assert _rviz_additional_env(ctx_sw) == {}

    monkeypatch.delenv('LIBGL_ALWAYS_SOFTWARE', raising=False)
    monkeypatch.setattr('platform.release', lambda: '6.8.0-ubuntu')
    ctx_native = LaunchContext()
    ctx_native.launch_configurations.update(map='test.yaml', use_rviz='true')
    assert _rviz_additional_env(ctx_native) == {}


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
