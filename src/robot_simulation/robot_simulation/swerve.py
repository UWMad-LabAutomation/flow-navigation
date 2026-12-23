# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Fixed-step FLOW simulation. No ROS, GPIO or motor access."""

import math
import random

from ruckig import ControlInterface, InputParameter, OutputParameter, Ruckig
import yaml

ZERO = (0., 0., 0.)


def load_profile(path, profile='shipped_launch'):
    """Resolve one speed profile without mutating the source configuration."""
    with open(path) as handle:
        config = yaml.safe_load(handle)
    profiles = config.pop('profiles')
    config.update(profiles[profile])
    return config


def rotate(twist, yaw):
    """Rotate planar velocity, preserving yaw rate."""
    c, s = math.cos(yaw), math.sin(yaw)
    x, y, w = twist
    return c*x - s*y, s*x + c*y, w


def integrate_pose(pose, body, dt):
    """Midpoint integration as in Vehicle._integrate_pose, including variable dt."""
    world = rotate(body, pose[2] + .5 * dt * body[2])
    return tuple(p + dt * v for p, v in zip(pose, world)), world


class Casters:
    """Four offset casters in motor order, with ideal steering and drive actuators."""

    def __init__(self, config):
        """Start with all wheels aligned along local +x."""
        self.layout = tuple(zip(config['caster_x'], config['caster_y'], strict=True))
        self.trail = config['trail']
        self.radius = config['radius']
        if len(self.layout) != 4 or config['lateral_offset'] or config['axis_sign'] != [1]*3:
            raise ValueError('Expected the four-caster FLOW model with identity axis signs')
        self.steer, self.drive = [0.]*4, [0.]*4
        self.steer_rate, self.drive_rate = [0.]*4, [0.]*4
        self.stall = config['faults']['caster_stall']
        self.scale = 1 + config['faults']['scale_error']
        self.noise = config['faults']['noise']
        self.rng = random.Random(0)

    def step(self, body, dt):
        """Return measured body velocity using the contact-point least squares inverse."""
        vx, vy, yaw = body
        b, r = self.trail, self.radius
        sx = sy = su = sv = radial = moment = 0.
        for k, (hx, hy) in enumerate(self.layout):
            c, s = math.cos(self.steer[k]), math.sin(self.steer[k])
            # C maps the pivot velocity to steering and drive rates (b_y = 0).
            ux, uy = vx - hy*yaw, vy + hx*yaw
            steer = (s*ux - c*uy) / b - yaw
            drive = (c*ux + s*uy) / r
            if k == self.stall:
                steer = 0.
            self.steer[k] += steer * dt
            self.drive[k] += drive * dt
            steer *= self.scale
            drive *= self.scale
            if self.noise:
                steer += self.rng.gauss(0., self.noise)
                drive += self.rng.gauss(0., self.noise)
            self.steer_rate[k], self.drive_rate[k] = steer, drive
            # Cq^-1 converts measured rates to contact velocities. Solve
            # (Cp.T Cp) v = Cp.T Cq^-1 dq by eliminating the translation rows.
            x, y = hx + b*c, hy + b*s
            u, v = b*s*steer + r*c*drive, -b*c*steer + r*s*drive
            sx += x
            sy += y
            su += u
            sv += v
            moment += x*v - y*u
            radial += x*x + y*y
        w = (moment - (sx*sv - sy*su)/4) / (radial - (sx*sx + sy*sy)/4)
        return (su + sy*w)/4, (sv - sx*w)/4, w


class Rail:
    """Ideal velocity-controlled stroke in metres above the lower limit."""

    def __init__(self, stroke, position, speed):
        """Seed a known simulation pose. Never home through an unknown scene."""
        if not (0 <= position <= stroke and 0 < stroke < math.inf and 0 < speed <= .10):
            raise ValueError('invalid rail limits')
        self.stroke, self.position, self.speed = stroke, position, speed
        self.velocity = self.request = 0.
        self.homing = 0

    def home(self, clear):
        """Start an explicit top then bottom sweep in an empty test fixture."""
        if clear is not True:
            raise ValueError('homing requires a confirmed clear stroke')
        self.homing, self.request = 1, 0.

    def step(self, dt, fresh):
        """Clamp travel at the switches and stop on loss of velocity commands."""
        v = self.request if fresh else 0.
        if self.homing:
            v = self.speed * self.homing
        v = max(-self.speed, min(self.speed, v))
        self.position = max(0., min(self.stroke, self.position + dt*v))
        hit = (self.position == 0. and v < 0) or (self.position == self.stroke and v > 0)
        self.velocity = 0. if hit else v
        if hit and self.homing:
            self.homing = -1 if self.homing == 1 else 0


class Swerve:
    """Local or world command input and fixed 200 Hz world-frame trajectory generator."""

    def __init__(self, config, initial_rail=0.):
        """Prepare an idle drive at the odometry origin."""
        self.config = config
        self.step_ns = round(1e9 / config['frequency'])
        self.dt = self.step_ns * 1e-9
        self.casters = Casters(config)
        self.initial_rail = initial_rail
        self.rail = Rail(config['stroke'], initial_rail, config['rail_speed'])
        self.otg = Ruckig(3, self.dt)
        self.inp, self.out = InputParameter(3), OutputParameter(3)
        self.inp.control_interface = ControlInterface.Velocity
        self.inp.max_acceleration = config['acceleration']
        self.inp.max_velocity = config['velocity']
        self.pose = self.body = self.world = self.achieved = ZERO
        self.braking = False
        self.tick = 0
        self.base_until = self.rail_until = 0
        self.previous_ns = None
        self.remainder = 0

    def command(self, values, frame='local'):
        """Resolve the local target once on receipt. An invalid command stops both axes."""
        if (len(values) not in (3, 4) or frame not in ('local', 'global')
                or not all(map(math.isfinite, values))):
            self.inp.target_velocity = ZERO
            self.rail.request = 0.
            raise ValueError('invalid velocity command')
        target = rotate(values[:3], self.pose[2]) if frame == 'local' else values[:3]
        self.inp.target_velocity = [max(-limit, min(limit, v)) for v, limit in
                                    zip(target, self.config['velocity'])]
        self.base_until = self.tick + round(self.config['timeout'] / self.dt)
        if len(values) == 4 and not self.rail.homing:
            self.rail.request = float(values[3])
            self.rail_until = self.tick + round(self.config['rail_timeout'] / self.dt)

    def step(self):
        """Integrate one nominal feedback round, including timeout and flip braking."""
        self.braking = (self.casters.stall >= 0 or
                        max(map(abs, self.casters.steer_rate)) > self.config['flip_rate'])
        if self.tick >= self.base_until or self.braking or self.rail.homing:
            self.inp.target_velocity = ZERO
        self.inp.current_position = self.pose
        self.otg.update(self.inp, self.out)
        self.out.pass_to_input(self.inp)
        local = rotate(self.out.new_velocity, -self.pose[2])
        self.body = self.casters.step(local, self.dt)
        # Encoder errors should drift odometry without moving a stationary base.
        self.achieved = local if self.casters.noise or self.casters.scale != 1. else self.body
        self.pose, self.world = integrate_pose(self.pose, self.body, self.dt)
        self.rail.step(self.dt, self.tick < self.rail_until)
        self.tick += 1

    def advance(self, ns):
        """Accumulate integer nanoseconds. Reset state on a simulation time reversal."""
        if self.previous_ns is not None and ns < self.previous_ns:
            self.__init__(self.config, self.initial_rail)
        if self.previous_ns is None:
            self.previous_ns = ns
            return 0
        count, self.remainder = divmod(ns - self.previous_ns + self.remainder, self.step_ns)
        self.previous_ns = ns
        for _ in range(count):
            self.step()
        return count
