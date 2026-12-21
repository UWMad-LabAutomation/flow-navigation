# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Check graphics selection across WSL, native Linux and explicit overrides."""

from pathlib import Path
import runpy

from launch import LaunchContext
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction,
    SetEnvironmentVariable,
)
import pytest
from robot_simulation.graphics_configuration import graphics_environment, is_software_gl


SOURCE = Path(__file__).resolve().parents[2]
FLOW_BASE_SIM = SOURCE / 'robot_simulation/launch/flow_base_sim.launch.py'


@pytest.fixture
def wsl_gpu(monkeypatch):
    """Represent a WSL host with the Mesa D3D12 driver and GPU device."""
    monkeypatch.setattr('platform.release', lambda: '6.6.87.2-microsoft-standard-WSL2')
    monkeypatch.setattr(Path, 'exists', lambda self: True)
    monkeypatch.setattr(Path, 'is_file', lambda self: True)


def test_wsl_selects_hardware_graphics(wsl_gpu):
    """Avoid silently rendering both interfaces on CPU when D3D12 is available."""
    assert graphics_environment({}) == {
        'MESA_LOADER_DRIVER_OVERRIDE': 'd3d12', 'GALLIUM_DRIVER': 'd3d12'}


def test_native_linux_keeps_its_driver(wsl_gpu, monkeypatch):
    """Do not force Windows graphics on the deployment target or native Linux."""
    monkeypatch.setattr('platform.release', lambda: '6.8.0-ubuntu')
    assert graphics_environment({}) == {}
    assert graphics_environment({'GALLIUM_DRIVER': 'd3d12'}) == {}


@pytest.mark.parametrize('environment', [
    {'LIBGL_ALWAYS_SOFTWARE': 'true'},
    {'LIBGL_ALWAYS_SOFTWARE': '1'},
    {'LIBGL_ALWAYS_SOFTWARE': 'YES'},
    {'LIBGL_ALWAYS_SOFTWARE': ' on '},
    {'GALLIUM_DRIVER': 'llvmpipe'},
    {'MESA_LOADER_DRIVER_OVERRIDE': 'zink'},
    {'MESA_LOADER_DRIVER_OVERRIDE': 'd3d12', 'GALLIUM_DRIVER': 'llvmpipe'},
    {'MESA_LOADER_DRIVER_OVERRIDE': 'd3d12', 'GALLIUM_DRIVER': 'd3d12'},
])
def test_explicit_graphics_choice_is_respected(wsl_gpu, environment):
    """Allow explicit troubleshooting settings instead of overriding the user."""
    assert graphics_environment(environment) == {}


def test_partial_d3d12_override_is_completed(wsl_gpu):
    """Pair partial D3D12 overrides so Mesa neither falls back to llvmpipe nor aborts."""
    assert graphics_environment({'MESA_LOADER_DRIVER_OVERRIDE': 'd3d12'}) == {
        'GALLIUM_DRIVER': 'd3d12'}
    assert graphics_environment({'GALLIUM_DRIVER': 'd3d12'}) == {
        'MESA_LOADER_DRIVER_OVERRIDE': 'd3d12'}


def test_libgl_always_software_zero_keeps_wsl_d3d12(wsl_gpu):
    """Treat explicit non-software LIBGL_ALWAYS_SOFTWARE=0 as GPU-eligible on WSL."""
    assert graphics_environment({'LIBGL_ALWAYS_SOFTWARE': '0'}) == {
        'MESA_LOADER_DRIVER_OVERRIDE': 'd3d12', 'GALLIUM_DRIVER': 'd3d12'}


def test_missing_wsl_gpu_does_not_force_d3d12(wsl_gpu, monkeypatch):
    """Leave the default renderer available when the host lacks GPU passthrough."""
    monkeypatch.setattr(Path, 'exists', lambda self: False)
    assert graphics_environment({}) == {}


def test_missing_d3d12_driver_does_not_force_d3d12(wsl_gpu, monkeypatch):
    """Do not set D3D12 overrides when d3d12_dri.so is absent."""
    monkeypatch.setattr(Path, 'is_file', lambda self: False)
    assert graphics_environment({}) == {}


def test_is_software_gl_detects_explicit_software_settings():
    """Distinguish explicit software rendering from D3D12 GPU configuration."""
    assert is_software_gl({'LIBGL_ALWAYS_SOFTWARE': '1'})
    assert is_software_gl({'GALLIUM_DRIVER': 'llvmpipe'})
    assert is_software_gl({'MESA_LOADER_DRIVER_OVERRIDE': 'swrast'})
    assert not is_software_gl({'LIBGL_ALWAYS_SOFTWARE': '0'})
    assert not is_software_gl({'GALLIUM_DRIVER': 'd3d12'})


def _run_flow_base_sim(monkeypatch, tmp_path, gui):
    """Evaluate flow_base_sim.launch.py without starting Gazebo."""
    world_copy = tmp_path / 'flow_base.sdf'
    world_copy.write_text('<sdf><world name="flow_base_world"/></sdf>')
    module = runpy.run_path(str(FLOW_BASE_SIM))
    monkeypatch.setitem(
        module['_launch_simulation'].__globals__,
        'configure_sensor_world',
        lambda *args, **kwargs: world_copy,
    )
    launch = module['generate_launch_description']()
    context = LaunchContext()
    context.launch_configurations['gui'] = gui
    actions = []
    for entity in launch.entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
        elif isinstance(entity, OpaqueFunction):
            actions.extend(entity.execute(context))
    return context, actions


def test_flow_base_sim_scopes_wsl_graphics_to_gui_gazebo(wsl_gpu, monkeypatch, tmp_path):
    """Scope D3D12 overrides to GUI Gazebo instead of leaking into non-GUI nodes."""
    for key in ('LIBGL_ALWAYS_SOFTWARE', 'GALLIUM_DRIVER', 'MESA_LOADER_DRIVER_OVERRIDE'):
        monkeypatch.delenv(key, raising=False)
    context, actions = _run_flow_base_sim(monkeypatch, tmp_path, gui='true')
    scoped = [a for a in actions if isinstance(a, GroupAction)]
    assert len(scoped) == 1
    sub = scoped[0].get_sub_entities()
    env_vars = {
        a.name[0].text: a.value[0].text
        for a in sub if isinstance(a, SetEnvironmentVariable)
    }
    assert env_vars == {'MESA_LOADER_DRIVER_OVERRIDE': 'd3d12', 'GALLIUM_DRIVER': 'd3d12'}
    assert any(isinstance(a, IncludeLaunchDescription) for a in sub)
    assert 'GALLIUM_DRIVER' not in context.environment
    assert 'MESA_LOADER_DRIVER_OVERRIDE' not in context.environment


def test_flow_base_sim_headless_and_software_override_skip_d3d12(wsl_gpu, monkeypatch, tmp_path):
    """Keep headless CPU-camera runs and software fallbacks free of D3D12 overrides."""
    for key in ('LIBGL_ALWAYS_SOFTWARE', 'GALLIUM_DRIVER', 'MESA_LOADER_DRIVER_OVERRIDE'):
        monkeypatch.delenv(key, raising=False)
    _, headless_actions = _run_flow_base_sim(monkeypatch, tmp_path, gui='false')
    assert not any(isinstance(a, GroupAction) for a in headless_actions)

    monkeypatch.setenv('LIBGL_ALWAYS_SOFTWARE', '1')
    _, sw_actions = _run_flow_base_sim(monkeypatch, tmp_path, gui='true')
    assert not any(isinstance(a, GroupAction) for a in sw_actions)
