# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Exercise the WSL diagnostic without a display, ROS nodes or real GUI processes."""

from pathlib import Path
import subprocess
from unittest.mock import Mock

import pytest


@pytest.fixture
def graphics(monkeypatch):
    """Load the source-tree diagnostic independently of the ROS overlay."""
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / 'scripts'))
    import check_wsl_graphics
    return check_wsl_graphics


def test_glxinfo_context(graphics, monkeypatch, tmp_path, capsys):
    """Keep the shell adapter, GUI settings and depth backend separate."""
    monkeypatch.setattr(graphics.platform, 'release', lambda: '6.6-microsoft-standard-WSL2')
    driver = Path('/usr/lib/aarch64-linux-gnu/dri/d3d12_dri.so')
    monkeypatch.setattr(Path, 'is_file', lambda path: path == driver)
    monkeypatch.setenv('GALLIUM_DRIVER', 'd3d12')
    monkeypatch.setattr(graphics.shutil, 'which', lambda name: name)
    output = ('    Accelerated: yes\nOpenGL vendor string: Microsoft Corporation\n'
              'OpenGL renderer string: D3D12 (NVIDIA GeForce GTX 1660 SUPER)\n')
    run = Mock(return_value=subprocess.CompletedProcess([], 0, output, ''))
    monkeypatch.setattr(subprocess, 'run', run)

    graphics.main(tmp_path)
    report = capsys.readouterr().out
    run.assert_called_once()
    assert run.call_args.args[0] == ['glxinfo', '-B']
    assert run.call_args.kwargs['env']['GALLIUM_DRIVER'] == 'd3d12'
    assert 'WSL: yes' in report
    assert f'Mesa D3D12 driver: present ({driver})' in report
    assert 'OpenGL vendor: Microsoft Corporation' in report
    assert 'OpenGL renderer: D3D12 (NVIDIA GeForce GTX 1660 SUPER)' in report
    assert 'no software marker' in report
    assert 'RViz: no visible process' in report
    assert 'Gazebo GUI: no visible process' in report
    assert 'FLOW CUDA camera' in report and 'first frame complete' in report


@pytest.mark.parametrize('first', [
    subprocess.CompletedProcess([], 1, '', 'unable to open display'),
    subprocess.CompletedProcess([], 0, 'OpenGL vendor string: incomplete\n', ''),
    subprocess.TimeoutExpired('glxinfo', 8),
    OSError('cannot execute glxinfo'),
])
def test_qtdiag_fallback(graphics, monkeypatch, first):
    """Use Qt's own vendor and renderer after a failed or incomplete GLX probe."""
    monkeypatch.setattr(graphics.shutil, 'which', lambda name: name)
    qt = '  LibGL Vendor: Mesa\n  Renderer: llvmpipe (LLVM 20.1.2, 256 bits)\n'
    run = Mock(side_effect=[first, subprocess.CompletedProcess([], 0, qt, '')])
    monkeypatch.setattr(subprocess, 'run', run)
    fields = graphics.probe_opengl()
    assert run.call_args.args[0] == ['qtdiag']
    assert fields == {'vendor': 'Mesa', 'renderer': 'llvmpipe (LLVM 20.1.2, 256 bits)'}
    assert graphics.software_status(fields) == 'yes'


@pytest.mark.parametrize('available', [False, True])
def test_no_context(graphics, monkeypatch, tmp_path, capsys, available):
    """Keep missing tools or a failed Qt context distinct from software rendering."""
    monkeypatch.setenv('LIBGL_ALWAYS_SOFTWARE', '1')
    monkeypatch.setattr(graphics.shutil, 'which',
                        lambda name: name if available and name == 'qtdiag' else None)
    run = Mock(return_value=subprocess.CompletedProcess([], 1, '', 'no display'))
    monkeypatch.setattr(subprocess, 'run', run)
    graphics.main(tmp_path)
    report = capsys.readouterr().out
    assert run.call_count == int(available)
    assert ('Exit 1: no display' if available else 'No glxinfo') in report
    assert 'OpenGL renderer: unknown' in report
    assert 'Software rendering (llvmpipe etc.): unknown' in report


def test_other_software_renderers(graphics):
    """Recognize software adapters even when the renderer includes D3D12."""
    assert graphics.software_status({'renderer': 'D3D12 (Microsoft Basic Render Driver)'}) == 'yes'
    assert graphics.software_status({'renderer': 'other', 'accelerated': 'no'}) == 'yes'


@pytest.mark.parametrize(('command', 'label'), [
    (b'/opt/ros/jazzy/lib/rviz2/rviz2\0-d\0view.rviz\0', 'RViz'),
    (b'gz sim gui\0\0', 'Gazebo GUI'),
    (b'gz sim server\0', 'Gazebo server'),
    (b'/usr/bin/ruby3.2\0/usr/bin/gz\0sim\0-r\0world.sdf\0', 'Gazebo (gz sim)'),
    (b'gz\0sim\0-g\0', 'Gazebo GUI'),
    (b'gz\0sim\0-s\0', 'Gazebo server'),
    (b'gz\0topic\0-l\0', None),
    (b'python3\0rviz2\0', None),
])
def test_process_names(graphics, command, label):
    """Recognize Harmonic and RViz without matching unrelated command arguments."""
    assert graphics.application(command) == label


@pytest.mark.parametrize(('settings', 'status'), [
    (b'MESA_LOADER_DRIVER_OVERRIDE=d3d12\0GALLIUM_DRIVER=d3d12\0', 'yes'),
    (b'GALLIUM_DRIVER=d3d12\0', 'partial'),
    (b'LIBGL_ALWAYS_SOFTWARE=1\0', 'no'),
])
def test_inherited_settings(graphics, tmp_path, capsys, settings, status):
    """Read only each PID's graphics settings, preserving empty and embedded equals."""
    gui = tmp_path / '101'
    gui.mkdir()
    (gui / 'cmdline').write_bytes(b'gz sim gui\0')
    (gui / 'environ').write_bytes(
        settings + b'PRIVATE=secret\0MESA_D3D12_DEFAULT_ADAPTER_NAME=A=B\0')
    rviz = tmp_path / '102'
    rviz.mkdir()
    (rviz / 'cmdline').write_bytes(b'rviz2\0')
    (rviz / 'environ').write_bytes(b'GALLIUM_DRIVER=\0')

    graphics.show_processes(tmp_path)
    gazebo, viewer = capsys.readouterr().out.split('RViz PID 102')
    assert 'Gazebo GUI PID 101' in gazebo
    assert f'Inherited D3D12 overrides: {status}' in gazebo
    assert 'MESA_D3D12_DEFAULT_ADAPTER_NAME=A=B' in gazebo
    assert 'secret' not in gazebo
    assert 'GALLIUM_DRIVER=<empty>' in viewer
    assert 'MESA_LOADER_DRIVER_OVERRIDE=<unset>' in viewer
    assert 'Inherited D3D12 overrides: no' in viewer


def test_unreadable_environment(graphics, tmp_path, capsys):
    """Avoid reporting missing overrides for an inaccessible or disappearing process."""
    server = tmp_path / '103'
    server.mkdir()
    (server / 'cmdline').write_bytes(b'gz sim server\0')
    graphics.show_processes(tmp_path)
    report = capsys.readouterr().out
    assert 'Inherited settings unavailable' in report
    assert 'Inherited D3D12 overrides' not in report
    assert 'Gazebo GUI: no visible process' in report
