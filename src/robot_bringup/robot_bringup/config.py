# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""
Hardware configuration with no defaults for hardware values.

Every key below must come from a measurement or a read of the Pi. A missing key stops
startup with a message naming it. Never fill these in from guesses.
"""

import math

import yaml

REQUIRED = {
    'host': str, 'port': int, 'i2rt_commit': str,
    'server_max_linear': float, 'server_max_angular': float,
    'server_max_linear_accel': float, 'server_max_angular_accel': float,
    'axis_signs': list, 'rail_zero_offset': float, 'rail_stroke': float,
    'odom_covariance': list, 'start_pose': list, 'latency': float,
    'cmd_timeout': float, 'bridge_silence': float, 'link_silence': float,
    'localization_mode': str,
}
SIGNS = 3


class ConfigError(ValueError):
    """Raised with the list of missing or invalid hardware values."""


def _finite(value):
    return type(value) in (int, float) and -math.inf < value < math.inf


def validate(data):
    """Return data after checking every required value, or raise ConfigError."""
    if not isinstance(data, dict):
        raise ConfigError('hardware.yaml must contain a mapping')
    problems = []
    for key, kind in REQUIRED.items():
        value = data.get(key)
        if value is None:
            problems.append(f'missing {key}')
        elif kind is float:
            if not _finite(value):
                problems.append(f'{key} must be finite')
            elif key == 'latency' and value < 0:
                problems.append('latency must be nonnegative')
            elif key not in ('latency', 'rail_zero_offset') and value <= 0:
                problems.append(f'{key} must be positive')
        elif type(value) is not kind:
            problems.append(f'{key} must be {kind.__name__}')
        elif kind is str and not value.strip():
            problems.append(f'{key} must not be blank')
        elif key == 'port' and not 1 <= value <= 65535:
            problems.append('port must be in 1..65535')
        elif kind is list:
            if not value or not all(_finite(v) for v in value):
                problems.append(f'{key} needs finite numbers')
            elif key == 'axis_signs' and (
                    len(value) != SIGNS or any(s not in (1, -1) for s in value)):
                problems.append('axis_signs must be three values of 1 or -1')
            elif key == 'start_pose' and len(value) != 3:
                problems.append('start_pose must contain x, y and yaw')
        elif key == 'localization_mode' and value not in ('amcl', 'external'):
            problems.append('localization_mode must be amcl or external')
    if problems:
        raise ConfigError('hardware.yaml: ' + '; '.join(problems))
    return data


def load(path):
    """Read and validate a hardware.yaml file."""
    with open(path) as handle:
        return validate(yaml.safe_load(handle) or {})
