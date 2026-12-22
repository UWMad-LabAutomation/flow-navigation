# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""
Walk a person around a closed route at a constant speed, as a Gazebo Python system.

The route maths is plain numpy so it can be tested without Gazebo. The Gazebo system sets
the model's pose from simulation time every physics step, so the walk is the same at any
real-time factor and the person never stops.
"""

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
    """Round every corner of a closed polygon of (x, y[, radius]) and return a dense loop."""
    items = [list(w) for w in waypoints]
    if len(items) < 3:
        raise ValueError('A route needs at least three waypoints')
    points = np.array([w[:2] for w in items], float)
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

    def pose_at(self, s):
        """Return (x, y, yaw) after walking s metres from the first point."""
        s = s % self.length
        x = np.interp(s, self.distance, self.closed[:, 0])
        y = np.interp(s, self.distance, self.closed[:, 1])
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


class PersonWalker:
    """Gazebo system: move the model it is attached to along a route at a fixed speed."""

    def configure(self, entity, sdf, ecm, event_mgr):
        """Read the route file, speed and start distance from the plugin's SDF."""
        from gz.sim8 import Model
        self.model = Model(entity)
        self.route = Route.load(sdf.get_string('route_file', '')[0])
        self.speed = float(sdf.get_double('speed', 1.2)[0])
        self.start = float(sdf.get_double('start', 0.0)[0])
        self.link = None
        # Set FLOW_WALKER_LOG to a file path to record the walk for checking.
        self.log = os.environ.get('FLOW_WALKER_LOG')
        self.last_log = -1.0

    def pre_update(self, info, ecm):
        """Place the person where the route puts it at the current simulation time."""
        from gz.math7 import Pose3d, Vector3d
        from gz.sim8 import Link
        if info.paused:
            return
        time = info.sim_time
        seconds = time.total_seconds() if hasattr(time, 'total_seconds') else float(time)
        s = self.start + self.speed * seconds
        x, y, yaw = self.route.pose_at(s)
        self.model.set_world_pose_cmd(ecm, Pose3d(x, y, FOOT_CLEARANCE, 0, 0, yaw))
        if self.link is None:
            self.link = Link(self.model.canonical_link(ecm))
        if self.log and seconds - self.last_log >= 0.5:
            self.last_log = seconds
            with open(self.log, 'a') as stream:
                stream.write(f'{seconds:.2f} {x:.3f} {y:.3f} {yaw:.3f}\n')
        # Give contacts the true velocity, so the person pushes like a walking body.
        self.link.set_linear_velocity(
            ecm, Vector3d(self.speed * math.cos(yaw), self.speed * math.sin(yaw), 0))


def get_system():
    """Return the system object the Gazebo Python loader asks for."""
    return PersonWalker()
