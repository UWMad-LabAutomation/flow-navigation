# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Move a Gazebo pedestrian along a straight out-and-back lane or a custom polygon."""

import json
import math
import os

import numpy as np

SPACING = 0.05
# The body has no gravity, so hold the feet just off the floor. Resting exactly on it gave
# the contact solver degenerate contacts and an occasional NaN.
FOOT_CLEARANCE = 0.02
DEFAULT_RADIUS = 0.6


def _fillet(previous, corner, following, radius):
    """Return arc points that round one corner, or the corner itself when it is straight."""
    a, b = previous - corner, following - corner
    la, lb = np.linalg.norm(a), np.linalg.norm(b)
    cosine = float(np.clip(a @ b / (la * lb), -1, 1))
    angle = math.acos(cosine)
    if angle > math.pi - 1e-3 or angle < 1e-3:
        return np.array([corner])
    # The arc touches each side this far from the corner. Never use more than half a side.
    reach = min(radius / math.tan(angle / 2), 0.5 * la, 0.5 * lb)
    radius = reach * math.tan(angle / 2)
    start, end = corner + a / la * reach, corner + b / lb * reach
    bisector = (a / la + b / lb)
    centre = corner + bisector / np.linalg.norm(bisector) * radius / math.sin(angle / 2)
    first = math.atan2(*(start - centre)[::-1])
    last = math.atan2(*(end - centre)[::-1])
    sweep = (last - first + math.pi) % (2 * math.pi) - math.pi
    steps = max(2, int(abs(sweep) * radius / SPACING))
    angles = first + sweep * np.linspace(0, 1, steps)
    return centre + radius * np.column_stack((np.cos(angles), np.sin(angles)))


def build_route(waypoints):
    """Sample a two-endpoint lane, or round the corners of a custom polygon."""
    items = [list(w) for w in waypoints]
    points = np.array([w[:2] for w in items], float)
    if len(items) < 2 or not np.isfinite(points).all():
        raise ValueError('A route needs at least two finite waypoints')
    if len(items) == 2:
        length = np.linalg.norm(points[1] - points[0])
        if length < SPACING:
            raise ValueError('The two lane endpoints must be separated')
        leg = np.linspace(*points, math.ceil(length / SPACING) + 1)
        return np.vstack([leg, leg[-2:0:-1]])
    radii = [w[2] if len(w) > 2 else DEFAULT_RADIUS for w in items]
    pieces = []
    for i in range(len(points)):
        pieces.append(_fillet(points[i - 1], points[i], points[(i + 1) % len(points)],
                              radii[i]))
    loop = np.vstack(pieces)
    # Resample to an even spacing so speed is the same on straights and in arcs.
    closed = np.vstack([loop, loop[:1]])
    lengths = np.r_[0, np.cumsum(np.linalg.norm(np.diff(closed, axis=0), axis=1))]
    count = max(8, int(round(lengths[-1] / SPACING)))
    samples = np.linspace(0, lengths[-1], count, endpoint=False)
    return np.column_stack([np.interp(samples, lengths, closed[:, k]) for k in (0, 1)])


class Route:
    """A closed loop sampled evenly, giving position and heading at any distance."""

    def __init__(self, loop):
        self.loop = np.asarray(loop, float)
        closed = np.vstack([self.loop, self.loop[:1]])
        steps = np.linalg.norm(np.diff(closed, axis=0), axis=1)
        self.distance = np.r_[0, np.cumsum(steps)]
        self.length = float(self.distance[-1])
        self.closed = closed
        self.shuttle = np.array_equal(closed, closed[::-1])
        if self.shuttle:
            self.heading = math.atan2(*(closed[1] - closed[0])[::-1])

    def pose_at(self, s):
        """Return (x, y, yaw) after walking s metres from the first point."""
        s = s % self.length
        x = np.interp(s, self.distance, self.closed[:, 0])
        y = np.interp(s, self.distance, self.closed[:, 1])
        if self.shuttle:
            return float(x), float(y), self.heading + (math.pi if s >= self.length/2 else 0.)
        # Look slightly ahead and behind so the heading is smooth around arcs.
        ahead = self.position(s + 0.15)
        behind = self.position(s - 0.15)
        return float(x), float(y), math.atan2(ahead[1] - behind[1], ahead[0] - behind[0])

    def position(self, s):
        """Return the (x, y) point s metres along the loop."""
        s = s % self.length
        return (np.interp(s, self.distance, self.closed[:, 0]),
                np.interp(s, self.distance, self.closed[:, 1]))

    def save(self, path):
        """Write the loop to a JSON file the Gazebo system reads."""
        with open(path, 'w') as stream:
            json.dump({'loop': np.round(self.loop, 4).tolist()}, stream)

    @classmethod
    def load(cls, path):
        """Read a loop written by save."""
        with open(path) as stream:
            return cls(json.load(stream)['loop'])


class Walk:
    """Move using elapsed sim time, slowing down to turn or give the robot room."""

    def __init__(self, route, speed, start):
        if not 0 < speed < math.inf or not math.isfinite(start):
            raise ValueError('Invalid walker speed or start')
        self.route, self.speed = route, speed
        self.s = start % route.length
        self.yaw = route.pose_at(self.s)[2]
        self.velocity = 0.

    def step(self, dt, robot):
        """Pause before catching the robot from behind or entering its occupied lane."""
        x, y, direction = self.route.pose_at(self.s)
        if not self.route.shuttle:
            self.s += self.speed*dt
            self.velocity = self.speed
            return self.route.pose_at(self.s)
        angle = math.remainder(direction-self.yaw, math.tau)
        if abs(angle) > 1.e-6:
            self.yaw += math.copysign(min(abs(angle), 2.*dt), angle)
            self.velocity = 0.
            return x, y, self.yaw
        half = self.route.length/2
        end = half if self.s < half else self.route.length
        remaining = end - self.s
        room = remaining
        if robot is None:
            room = 0.
        else:
            rx, ry, heading = robot
            dx, dy = rx-x, ry-y
            along = dx*math.cos(direction) + dy*math.sin(direction)
            across = abs(dx*math.sin(direction) - dy*math.cos(direction))
            behind = dx*math.cos(heading) + dy*math.sin(heading) > 0.
            if along > 0. and across < 2.:
                if behind:
                    room = min(room, along-2.)
                elif across < 1.05:
                    room = min(room, along-1.4)
        # 0.8 m/s² approach and braking, including the endpoint turns. No
        # catch-up jump after a pause. The simulated human never steers the robot.
        self.velocity = min(self.speed, self.velocity + .8*dt, math.sqrt(1.6*max(0., room)))
        travel = min(self.velocity*dt, max(0., room))
        if travel >= remaining:
            self.s = end % self.route.length
            self.velocity = 0.
        else:
            self.s += travel
        x, y = self.route.position(self.s)
        return x, y, self.yaw


class PersonWalker:
    """Use Gazebo pose only to govern the person, never for robot perception."""

    def configure(self, entity, sdf, ecm, event_mgr):
        """Read the route file, speed and start distance from the plugin's SDF."""
        from gz.sim8 import Model
        self.model = Model(entity)
        self.route = Route.load(sdf.get_string('route_file', '')[0])
        self.speed = float(sdf.get_double('speed', 1.2)[0])
        self.start = float(sdf.get_double('start', 0.0)[0])
        self.walk = Walk(self.route, self.speed, self.start)
        self.last_time = 0.
        self.robot = None
        self.link = None
        # Set FLOW_WALKER_LOG to a file path to record the walk for checking.
        self.log = os.environ.get('FLOW_WALKER_LOG')
        self.last_log = -1.0

    def pre_update(self, info, ecm):
        """Place the person where the route puts it at the current simulation time."""
        from gz.math7 import Pose3d, Vector3d
        from gz.sim8 import Link, Model, World, world_entity
        if info.paused:
            return
        time = info.sim_time
        seconds = time.total_seconds() if hasattr(time, 'total_seconds') else float(time)
        if self.robot is None:
            entity = World(world_entity(ecm)).model_by_name(ecm, 'flow_base')
            if entity:
                self.robot = Link(Model(entity).canonical_link(ecm))
                self.robot.enable_velocity_checks(ecm)
        pose = self.robot.world_pose(ecm) if self.robot else None
        robot = None if pose is None else (pose.pos().x(), pose.pos().y(), pose.rot().yaw())
        if seconds < self.last_time:
            self.walk = Walk(self.route, self.speed, self.start)
            self.last_time = 0.
        x, y, yaw = self.walk.step(min(.05, seconds-self.last_time), robot)
        self.last_time = seconds
        self.model.set_world_pose_cmd(ecm, Pose3d(x, y, FOOT_CLEARANCE, 0, 0, yaw))
        if self.link is None:
            self.link = Link(self.model.canonical_link(ecm))
        if self.log and seconds - self.last_log >= 0.5:
            self.last_log = seconds
            with open(self.log, 'a') as stream:
                stream.write(f'{seconds:.2f} {x:.3f} {y:.3f} {yaw:.3f}\n')
        speed = self.walk.velocity
        self.link.set_linear_velocity(
            ecm, Vector3d(speed * math.cos(yaw), speed * math.sin(yaw), 0))


def get_system():
    """Return the system object the Gazebo Python loader asks for."""
    return PersonWalker()
