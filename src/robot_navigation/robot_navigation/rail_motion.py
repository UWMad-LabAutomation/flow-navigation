# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Speed- and acceleration-limited rail setpoints, kept free of ROS for testing."""

import math


def stroke_from_height(height, height_offset):
    """Convert beam-top height above the floor (m) to rail stroke (m above the lower limit)."""
    return height - height_offset


def height_from_stroke(stroke, height_offset):
    """Convert rail stroke (m above the lower limit) to beam-top height above the floor (m)."""
    return stroke + height_offset


class RailProfile:
    """Trapezoidal motion that ramps the commanded speed so the motor draw stays gentle."""

    def __init__(self, position, max_speed, max_accel):
        """Start at rest at ``position`` (metres)."""
        if not (max_speed > 0 and max_accel > 0 and math.isfinite(position)):
            raise ValueError('Rail speed, acceleration and position must be finite and positive')
        self.position = position
        self.velocity = 0.
        self.target = position
        self.max_speed = max_speed
        self.max_accel = max_accel
        self.limit = max_speed

    def go(self, target, speed_scale=1.):
        """Aim for ``target`` at up to ``speed_scale`` of the maximum speed."""
        self.target = target
        self.limit = self.max_speed * min(max(speed_scale, 1e-3), 1.)

    def stop(self):
        """Decelerate to rest where the ramp allows."""
        stopping = self.velocity * abs(self.velocity) / (2 * self.max_accel)
        self.target = self.position + stopping

    @property
    def done(self):
        """Report whether the rail is at rest on the target."""
        return abs(self.target - self.position) < 1e-6 and abs(self.velocity) < 1e-6

    def step(self, dt):
        """Advance by ``dt`` seconds and return the new setpoint position."""
        error = self.target - self.position
        accel, velocity = self.max_accel, self.velocity
        if abs(error) < 1e-6 and abs(velocity) <= accel * dt:
            self.position, self.velocity = self.target, 0.
            return self.position
        direction = math.copysign(1., error)
        braking = velocity * abs(velocity) / (2 * accel)
        if velocity and math.copysign(1., velocity) != direction:
            command = -math.copysign(accel, velocity)  # heading away from the target
        elif abs(error) <= abs(braking) + 1e-12:
            # Land exactly: the deceleration that stops at the target, within the limit.
            command = -math.copysign(
                min(accel, velocity * velocity / (2 * max(abs(error), 1e-9))), velocity)
        elif abs(velocity) > self.limit + 1e-12:
            command = -math.copysign(accel, velocity)
        else:
            command = direction * accel
        new = velocity + command * dt
        if velocity and math.copysign(1., new) != math.copysign(1., velocity) and (
                abs(error) <= abs(braking) + 1e-12 or command * velocity < 0):
            new = 0.
        new = max(-self.limit, min(self.limit, new))
        self.position += .5 * (velocity + new) * dt
        self.velocity = new
        if (self.target - self.position) * direction < 0:  # never pass the target
            self.position, self.velocity = self.target, 0.
        return self.position
