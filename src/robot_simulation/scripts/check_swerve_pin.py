# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Compare simulation constants and integration with the read-only i2rt checkout."""

import ast
import inspect
import math
from pathlib import Path
import subprocess
from types import SimpleNamespace

from i2rt.flow_base import caster_steering_check, flow_base_controller as base
from i2rt.flow_base import linear_rail_controller
from i2rt.flow_base.tests import test_odometry_integration as tests
import numpy as np
from robot_simulation.swerve import integrate_pose, load_profile


def main():
    """Check both sets of software limits without constructing a hardware controller."""
    config = Path(__file__).resolve().parents[1] / 'config/swerve.yaml'
    source = Path(base.__file__)
    rev = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=source.parent, text=True)
    shipped = load_profile(config)
    assert rev.strip() == shipped['revision']
    signature = inspect.signature(base.LinearRailVehicle).parameters
    defaults = load_profile(config, 'class_defaults')
    for key, actual in {
        'port': base.BASE_DEFAULT_PORT, 'frequency': base.CONTROL_FREQ,
        'caster_x': base.h_x, 'caster_y': base.h_y, 'radius': base.r, 'axis_sign': base.AXIS_SIGN,
        'trail': base.b_x, 'lateral_offset': base.b_y,
        'timeout': 2.5 * base.POLICY_CONTROL_PERIOD,
        'rail_timeout': linear_rail_controller.COMMAND_TIMEOUT,
        'flip_rate': caster_steering_check.RUNAWAY_RATE,
        'stroke': signature['total_stroke_m'].default,
    }.items():
        np.testing.assert_array_equal(shipped[key], actual, err_msg=key)
    # The shipped settings live inside the CLI, which would open the CAN bus if run.
    main_block = next(node for node in ast.parse(source.read_text()).body
                      if isinstance(node, ast.If) and '__main__' in ast.unparse(node.test))
    for key, name in [('velocity', 'max_vel'), ('acceleration', 'max_accel')]:
        np.testing.assert_array_equal(defaults[key], signature['vehicle_' + name].default)
        expr, = [n.value for n in main_block.body if isinstance(n, ast.Assign)
                 and ast.unparse(n.targets[0]) == name]
        real = [math.pi if ast.unparse(v) == 'np.pi' else ast.literal_eval(v)
                for v in expr.args[0].elts]
        np.testing.assert_array_equal(shipped[key], real)
    # Run the upstream assertions with only the integrator reference substituted in memory.
    tests.Vehicle = SimpleNamespace(_integrate_pose=integrate_pose)
    checks = [fn for name, fn in vars(tests).items() if name.startswith('test_')]
    assert checks
    for check in checks:
        check()
    print(f'{rev.strip()} profiles match, {len(checks)} odometry checks passed')


if __name__ == '__main__':
    main()
