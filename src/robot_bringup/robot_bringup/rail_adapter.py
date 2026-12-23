# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""
Turn a rail height request into capped velocity commands for the i2rt rail.

i2rt position is 0 at the bottom and positive up; the repo joint is
i2rt position minus rail_zero_offset (0.75 m in the plan, from config, never assumed here).
"""

import math

MAX_SPEED = 0.10  # m/s, user limit for all rail motion


class RailRefusal(ValueError):
    """Raised when a rail request must not be executed."""


def to_joint(i2rt_position, offset):
    """Convert an i2rt rail position to the repo joint value."""
    return i2rt_position - offset


def to_i2rt(joint, offset):
    """Convert a repo joint value to an i2rt rail position."""
    return joint + offset


class RailAdapter:
    """Proportional velocity loop with limit, homing and timeout guards."""

    def __init__(self, offset, stroke, margin=0.01, gain=1.0, tolerance=0.005):
        """Create an unhomed adapter; nothing moves until homed is set."""
        if (not all(math.isfinite(v) for v in (offset, stroke, margin, gain, tolerance))
                or margin < 0 or stroke <= 2 * margin or gain <= 0 or tolerance < 0):
            raise RailRefusal('invalid rail geometry or control parameters')
        self.offset, self.stroke, self.margin = offset, stroke, margin
        self.gain, self.tolerance = gain, tolerance
        self.homed = False

    def check_target(self, i2rt_target, stroke_clear):
        """Refuse unknown clearance, unhomed rail and out-of-stroke targets."""
        if stroke_clear is not True:
            raise RailRefusal('stroke clearance unknown or blocked')
        if self.homed is not True:
            raise RailRefusal('rail not homed')
        if not (math.isfinite(i2rt_target)
                and self.margin <= i2rt_target <= self.stroke - self.margin):
            raise RailRefusal('target outside stroke')

    def velocity(self, position, target, *, stroke_clear=None, top_limit=None,
                 bottom_limit=None, fresh=None):
        """Return the commanded m/s: zero when stale, at a limit, or on target."""
        if (fresh is not True or type(top_limit) is not bool or type(bottom_limit) is not bool
                or position is None or target is None or not 0 <= position <= self.stroke):
            return 0.0
        try:
            self.check_target(target, stroke_clear)
        except RailRefusal:
            return 0.0
        error = target - position
        if abs(error) <= self.tolerance:
            return 0.0
        if (error > 0 and top_limit) or (error < 0 and bottom_limit):
            return 0.0
        return max(-MAX_SPEED, min(MAX_SPEED, self.gain * error))
