#!/usr/bin/env python3
# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Check WSL graphics and running GUI environments without starting a simulation."""

import os
from pathlib import Path
import platform
import shutil
import subprocess


# Match the launcher's search locations without requiring a sourced ROS overlay.
D3D12_PATHS = (
    Path('/usr/lib/x86_64-linux-gnu/dri/d3d12_dri.so'),
    Path('/usr/lib/aarch64-linux-gnu/dri/d3d12_dri.so'),
    Path('/usr/lib/dri/d3d12_dri.so'),
    Path('/usr/lib64/dri/d3d12_dri.so'),
)
DRIVERS = ('MESA_LOADER_DRIVER_OVERRIDE', 'GALLIUM_DRIVER')
GRAPHICS = DRIVERS + ('LIBGL_ALWAYS_SOFTWARE', 'MESA_D3D12_DEFAULT_ADAPTER_NAME')
SOFTWARE = ('llvmpipe', 'softpipe', 'swrast', 'software rasterizer',
            'microsoft basic render driver')


def show_environment(environment):
    """Print only the graphics settings relevant to driver selection."""
    for key in GRAPHICS:
        value = environment.get(key, '<unset>')
        print(f'  {key}={value or "<empty>"}')


def parse_opengl(output):
    """Read the GL context fields shared by glxinfo -B and Qt's qtdiag."""
    fields = {}
    for line in output.splitlines():
        key, _, value = line.strip().partition(':')
        if key in ('OpenGL renderer string', 'Renderer'):
            fields['renderer'] = value.strip()
        elif key in ('OpenGL vendor string', 'LibGL Vendor'):
            fields['vendor'] = value.strip()
        elif key == 'Accelerated':
            fields['accelerated'] = value.strip().lower()
    return fields


def probe_opengl():
    """Try qtdiag if glxinfo is missing or fails to identify a renderer."""
    attempted = False
    for command in (['glxinfo', '-B'], ['qtdiag']):
        if not shutil.which(command[0]):
            continue
        attempted = True
        print(f'  Probe: {" ".join(command)}')
        try:
            result = subprocess.run(
                command, capture_output=True, text=True, errors='replace', timeout=8,
                env={**os.environ, 'LC_ALL': 'C'})
        except (OSError, subprocess.TimeoutExpired) as error:
            print(f'  Probe failed: {error}')
            continue

        if result.returncode:
            detail = (result.stderr or result.stdout).strip().splitlines()
            print(f'  Exit {result.returncode}: {detail[0][:160] if detail else "no details"}')
            continue

        fields = parse_opengl(result.stdout)
        if fields.get('renderer'):
            return fields
        print('  No OpenGL renderer reported.')

    if not attempted:
        print('  No glxinfo (mesa-utils) or qtdiag found on PATH.')
    return {}


def software_status(fields):
    """Distinguish reported software rendering from an unavailable probe."""
    renderer = fields.get('renderer', '').lower()
    if fields.get('accelerated') == 'no' or any(name in renderer for name in SOFTWARE):
        return 'yes'
    return 'no software marker' if renderer else 'unknown'


def application(cmdline):
    """Recognize RViz, Harmonic process titles and the gz sim launcher."""
    args = cmdline.rstrip(b'\0').split(b'\0')
    name = os.path.basename(args[0]).strip()
    if name == b'rviz2':
        return 'RViz'
    if name in (b'gz sim gui', b'gz-sim-gui'):
        return 'Gazebo GUI'
    if name in (b'gz sim server', b'gz-sim-server'):
        return 'Gazebo server'
    if name.startswith(b'ruby'):
        args = args[1:]
    if len(args) >= 2 and os.path.basename(args[0]) == b'gz' and args[1] == b'sim':
        if b'-g' in args[2:]:
            return 'Gazebo GUI'
        if b'-s' in args[2:]:
            return 'Gazebo server'
        return 'Gazebo (gz sim)'
    return None


def process_environment(data):
    """Extract allowlisted keys from a NUL-separated Linux process environment."""
    environment = {}
    for entry in data.split(b'\0'):
        key, separator, value = entry.partition(b'=')
        if separator and os.fsdecode(key) in GRAPHICS:
            environment[os.fsdecode(key)] = os.fsdecode(value)
    return environment


def show_processes(proc):
    """Inspect launch settings separately for each visible process of this user."""
    found = set()
    for directory in sorted(proc.glob('[0-9]*')):
        try:
            if directory.stat().st_uid != os.getuid():
                continue
            label = application((directory / 'cmdline').read_bytes())
        except OSError:
            continue
        if not label:
            continue

        found.add(label)
        print(f'{label} PID {directory.name}')
        try:
            environment = process_environment((directory / 'environ').read_bytes())
        except OSError as error:
            print(f'  Inherited settings unavailable: {error.strerror}')
            continue

        show_environment(environment)
        count = sum(environment.get(key) == 'd3d12' for key in DRIVERS)
        print(f'  Inherited D3D12 overrides: {("no", "partial", "yes")[count]}')

    for label in ('RViz', 'Gazebo GUI'):
        if label not in found:
            print(f'{label}: no visible process for this user')


def main(proc=Path('/proc')):
    """Report graphics availability, probe results and inherited launch settings."""
    release = platform.release()
    wsl = 'microsoft' in release.lower() or 'wsl' in release.lower()
    print(f'WSL: {"yes" if wsl else "no"} ({release})')
    print(f'/dev/dxg: {"present" if Path("/dev/dxg").exists() else "missing"}')
    driver = next((path for path in D3D12_PATHS if path.is_file()), None)
    print(f'Mesa D3D12 driver: present ({driver})' if driver else 'Mesa D3D12 driver: missing')

    print('\nOpenGL probe (current shell)')
    show_environment(os.environ)
    fields = probe_opengl()
    print(f'  OpenGL vendor: {fields.get("vendor") or "unknown"}')
    print(f'  OpenGL renderer: {fields.get("renderer") or "unknown"}')
    print(f'  Software rendering (llvmpipe etc.): {software_status(fields)}')

    print('\nProcess environments (settings alone cannot confirm a live renderer)')
    show_processes(proc)
    print('\nThe depth camera selects CUDA or CPU rays independently of GUI OpenGL.')
    print('Check the Gazebo server log for "FLOW CUDA camera" and "first frame complete".')


if __name__ == '__main__':
    main()
