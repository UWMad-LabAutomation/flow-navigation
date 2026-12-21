# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Select WSLg hardware OpenGL for Gazebo/RViz without changing system settings."""

import os
from pathlib import Path
import platform


_SOFTWARE_VALUES = ('1', 'true', 'yes', 'on')
_D3D12_DRI_PATHS = (
    Path('/usr/lib/x86_64-linux-gnu/dri/d3d12_dri.so'),
    Path('/usr/lib/aarch64-linux-gnu/dri/d3d12_dri.so'),
    Path('/usr/lib/dri/d3d12_dri.so'),
    Path('/usr/lib64/dri/d3d12_dri.so'),
)


def is_software_gl(environ=None):
    """Return True when the environment explicitly selects software OpenGL."""
    environ = os.environ if environ is None else environ
    if environ.get('LIBGL_ALWAYS_SOFTWARE', '').strip().lower() in _SOFTWARE_VALUES:
        return True
    gallium = environ.get('GALLIUM_DRIVER', '').strip()
    loader = environ.get('MESA_LOADER_DRIVER_OVERRIDE', '').strip()
    return gallium in ('llvmpipe', 'softpipe') or loader in ('swrast', 'kms_swrast')


def is_wsl_d3d12_available():
    """Return True on WSL hosts with /dev/dxg and the Mesa D3D12 DRI driver."""
    return ('microsoft' in platform.release().lower()
            and Path('/dev/dxg').exists()
            and any(path.is_file() for path in _D3D12_DRI_PATHS))


def graphics_environment(environ=None):
    """Use Mesa D3D12 on GPU-capable WSL, respecting explicit user overrides."""
    environ = os.environ if environ is None else environ
    if environ.get('LIBGL_ALWAYS_SOFTWARE', '').strip().lower() in _SOFTWARE_VALUES:
        return {}
    gallium = environ.get('GALLIUM_DRIVER', '').strip()
    loader = environ.get('MESA_LOADER_DRIVER_OVERRIDE', '').strip()
    if (gallium and gallium != 'd3d12') or (loader and loader != 'd3d12'):
        return {}
    if gallium == 'd3d12' and loader == 'd3d12':
        return {}
    if not is_wsl_d3d12_available():
        return {}
    updates = {}
    if loader != 'd3d12':
        updates['MESA_LOADER_DRIVER_OVERRIDE'] = 'd3d12'
    if gallium != 'd3d12':
        updates['GALLIUM_DRIVER'] = 'd3d12'
    return updates
