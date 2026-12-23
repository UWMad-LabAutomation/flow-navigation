# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Check simulation launch defaults and localization ownership without starting nodes."""

from contextlib import nullcontext
import math
from pathlib import Path
import runpy
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import (
    DeclareLaunchArgument, GroupAction, OpaqueFunction, SetEnvironmentVariable,
)
from launch_ros.actions import Node
import pytest
import yaml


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
            'ceiling': 'true', 'people': 'auto', 'layout': 'mse_lab_approx',
            'clock_rate': '50', 'camera_fps': 'auto', 'camera_far': '6.0', 'camera_batch': 'true',
            'camera_ray_width': 'auto', 'camera_ray_height': 'auto', 'depth_image': 'true',
            'camera_backend': 'auto', 'depth_window': 'auto',
            'use_imu': 'true', 'gui': 'true', 'use_rviz': 'true',
            'drive': 'swerve', 'swerve_profile': 'shipped_launch', 'localization': 'amcl',
            'robot_model': 'lab_twin', 'full_collisions': 'true', 'show_ceiling': 'false'}.items():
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
@pytest.mark.parametrize('layers', [None, 'false'])
def test_lab_launch_with_imported_assets(monkeypatch, tmp_path, layers):
    """Check the generated default lab and the explicit flat navigation override."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    monkeypatch.delenv('LIBGL_ALWAYS_SOFTWARE', raising=False)
    context = LaunchContext()
    if layers is not None:
        context.launch_configurations.update(layers=layers, drive='mecanum',
                                             robot_model='auto', full_collisions='false')
    travel = Path(get_package_share_directory('robot_description')) / 'urdf/lab_twin/travel.xacro'
    if layers is None and not travel.is_file():
        with pytest.raises(FileNotFoundError, match='import_lab_twin'):
            _execute_lab_actions(context, run_launch_lab=True)
        return
    returned = _execute_lab_actions(context, run_launch_lab=True)
    args = dict(returned[-1].launch_arguments)
    assert args['drive'].perform(context) == ('swerve' if layers is None else 'mecanum')
    assert args['robot_model'].perform(context) == ('lab_twin' if layers is None else 'auto')
    assert args['swerve_profile'].perform(context) == 'shipped_launch'
    assert args['camera_batch'].perform(context) == 'true'
    assert args['planner'].perform(context) == 'omni'
    world = ET.parse(args['world']).find('world')
    pose = world.findtext("model[@name='flow_base']/pose").split()
    assert [float(pose[i]) for i in (0, 1, 5)] == pytest.approx([-2.6, .9, -math.pi / 2])
    walker = world.find("model[@name='person_0']/plugin")
    assert walker.findtext('module_name') == 'robot_simulation.person_walker'
    assert float(walker.findtext('speed')) == pytest.approx(.6)
    meshes = [Path(e.text).name for e in world.iter('uri')]
    assert [name for name in meshes if name.startswith('ceiling')] == ['ceiling_0.obj']
    nodes = [action.node_executable for action in returned if isinstance(action, Node)]
    assert 'depth_view' in nodes
    if layers is None:
        assert args['swerve_rail'] == 'true'
        assert 'rail_controller' in nodes
        assert Path(args['controller_overrides']).name == 'nav2_lab_omni.yaml'
        params = yaml.safe_load(Path(args['params_file']).read_text())
        monitor = params['collision_monitor']['ros__parameters']
        assert {'low', 'middle', 'upper'} <= set(monitor['observation_sources'])
        assert 'rail_points' in monitor['Rail']['sources_names']
    else:
        assert 'rail_controller' not in nodes
        assert 'controller_overrides' not in args


@pytest.mark.skipif(not LAB_URDF.is_file(), reason='Private lab not imported')
@pytest.mark.parametrize('options,expanded,open_door,person', [
    ({'people': 'none'}, True, True, False),
    ({'layout': 'none'}, False, True, True),
    ({'hallway': 'false'}, False, False, False),
])
def test_lab_scene_switches(monkeypatch, tmp_path, options, expanded, open_door, person):
    """Exercise the nonempty CLI values and the closed-room override."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    context = LaunchContext()
    context.launch_configurations.update(options, robot_model='auto')
    actions = _execute_lab_actions(context, run_launch_lab=True)
    world = ET.parse(dict(actions[-1].launch_arguments)['world']).find('world')
    assert (world.find("model[@name='fuel_models']") is not None) == expanded
    assert (world.find("model[@name='person_0']") is not None) == person
    assert any(e.text.endswith('/trim_open.obj') for e in world.iter('uri')) == open_door


@pytest.mark.skipif(not LAB_URDF.is_file(), reason='Private lab not imported')
@pytest.mark.parametrize('x,y', [('-2.16', '-13.05'), ('-2.13', '-11.0')])
def test_reject_spawn_anywhere_on_walk(monkeypatch, tmp_path, x, y):
    """Block the initial pose and a later part of the walk before starting any nodes."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    context = LaunchContext()
    context.launch_configurations.update(spawn_x=x, spawn_y=y, robot_model='auto')
    with pytest.raises(ValueError, match="^Can not spawn in person's path$"):
        _execute_lab_actions(context, run_launch_lab=True)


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


@pytest.mark.parametrize('slam,mode,expected', [
    ('false', 'amcl', ['map_server', 'localization_scan', 'amcl']),
    ('true', 'amcl', ['async_slam_toolbox_node']),
    ('false', 'external', ['map_server']),
    ('true', 'external', None),
])
def test_localization_ownership(slam, mode, expected, monkeypatch, tmp_path):
    """Preserve one map to odom owner and keep the same Nav2 servers."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    context = LaunchContext()
    context.launch_configurations.update(map='test.yaml', slam=slam, localization=mode)
    launch = runpy.run_path(str(LAUNCH / 'navigation_launch.py'))['generate_launch_description']()
    executables = []
    guard = (pytest.raises(ValueError, match='localization:=external')
             if expected is None else nullcontext())
    with guard:
        for action in launch.entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
            elif isinstance(action, OpaqueFunction):
                executables.extend(node.node_executable for node in action.execute(context))
    if expected is not None:
        assert executables == expected + [
            'lifecycle_manager', 'controller_server', 'planner_server']
