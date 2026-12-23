# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""
Safety layers L1 to L3 as small, clock-injected state machines.

Each layer decides on its own and returns True when the base must be commanded zero.
Callers pass the time, so tests need no sleeping and the bridge can use ROS time (L1)
or wall time (L2, L3) as the plan requires.
"""

import math


class StaleCommand:
    """L1: a /cmd_vel older than limit seconds (ROS time) becomes an explicit zero."""

    def __init__(self, limit=0.2):
        """Start with no command seen, which is stale."""
        self.limit, self.stamp = limit, None

    def feed(self, now):
        """Record a received command."""
        self.stamp = now

    def must_zero(self, now):
        """Return True when no fresh command exists."""
        return self.stamp is None or not 0 <= now - self.stamp <= self.limit


class LinkSilence:
    """L2 and L3: a peer silent for more than limit wall seconds. L2 latches."""

    def __init__(self, limit, latch=False):
        """Set the silence limit; latch keeps the fault until reset()."""
        self.limit, self.latch, self.stamp, self.latched = limit, latch, None, False

    def feed(self, now):
        """Record a heartbeat or reply."""
        self.stamp = now

    def must_zero(self, now):
        """Return True while the peer is silent (or latched)."""
        silent = self.stamp is None or not 0 <= now - self.stamp <= self.limit
        if silent and self.latch:
            self.latched = True
        return silent or self.latched

    def reset(self, now):
        """Clear a latched fault only after the peer has resumed replying."""
        if self.stamp is not None and 0 <= now - self.stamp <= self.limit:
            self.latched = False


def command_fault(command, limits):
    """
    Return a reason string if a (vx, vy, wz) command is unsafe, else ''.

    limits is (max_linear, max_angular). Non-finite or over-limit means zero + fault.
    """
    if len(limits) != 2 or not all(math.isfinite(v) and v > 0 for v in limits):
        return 'invalid_limits'
    if len(command) != 3:
        return 'invalid_command'
    if not all(math.isfinite(c) for c in command):
        return 'non_finite_command'
    if math.hypot(command[0], command[1]) > limits[0] or abs(command[2]) > limits[1]:
        return 'over_limit_command'
    return ''
