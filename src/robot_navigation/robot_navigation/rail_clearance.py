# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Check whether the vertical rail can move, using the lab height map the planner uses."""

import math

import numpy as np


def box_overlaps(center, half, yaw, boxes):
    """Test a robot rectangle against obstacle rectangles on both pairs of local axes."""
    dx, dy = (boxes[:, :2] - center).T
    hx, hy = boxes[:, 2:4].T
    c, s = math.cos(yaw), math.sin(yaw)
    # Live cells and legacy bounds are axis-aligned. Version 2 appends yaw after z0, z1.
    if boxes.shape[1] == 7:
        co, so = np.cos(boxes[:, 6]), np.sin(boxes[:, 6])
    else:
        co, so = 1., 0.
    ca, sa = abs(c * co + s * so), abs(s * co - c * so)
    bx, by = half
    return ((abs(co * dx + so * dy) <= hx + ca * bx + sa * by)
            & (abs(co * dy - so * dx) <= hy + sa * bx + ca * by)
            & (abs(c * dx + s * dy) <= bx + ca * hx + sa * hy)
            & (abs(c * dy - s * dx) <= by + sa * hx + ca * hy))


class RailClearance:
    """Oriented-box tests between the robot's components and the lab, over lift heights."""

    def __init__(self, path):
        """Load the file written by lab_heights.configure (same one the C++ planner reads)."""
        tokens = open(path).read().split()
        oriented = tokens[:1] == ['v2']
        pos = 1 if oriented else 0

        def take(count):
            nonlocal pos
            values = tokens[pos:pos + count]
            if len(values) != count:
                raise ValueError('Truncated lab height map')
            pos += count
            return values

        self.width, self.height = int(take(1)[0]), int(take(1)[0])
        self.origin = np.array(take(2), float)
        count = int(take(1)[0])
        self.q_min, self.q_max = (float(v) for v in take(2))
        if not (self.width > 0 and self.height > 0 and count > 0
                and self.q_min <= 0 <= self.q_max):
            raise ValueError('Invalid lab height map header')
        self.top = self.origin + [self.width * .05, self.height * .05]
        self.components = []
        for _ in range(count):
            name = take(1)[0]
            x, y, hx, hy, z0, z1 = (float(v) for v in take(6))
            moving, size = int(take(1)[0]), int(take(1)[0])
            fields = 7 if oriented else 6
            names, boxes = [], np.empty((size, fields))
            for k in range(size):
                names.append(take(1)[0])
                boxes[k] = [float(v) for v in take(fields)]
            if not np.isfinite(boxes).all():
                raise ValueError('Non-finite lab obstacle')
            self.components.append({
                'name': name, 'center': np.array([x, y]), 'half': np.array([hx, hy]),
                'z': (z0, z1), 'moving': bool(moving), 'names': names, 'boxes': boxes})
        self.masks = np.array(take(self.width * self.height), int).reshape(
            self.height, self.width)
        self._live = np.empty((0, 4))

    def set_live(self, lethal):
        """Treat lethal cells over statically free space as obstacles at every height."""
        lethal = np.asarray(lethal, bool)
        if lethal.shape != self.masks.shape:
            raise ValueError('Live obstacle grid does not match the lab map')
        j, i = np.nonzero(lethal & (self.masks == 0))
        centers = self.origin + (np.column_stack((i, j)) + .5) * .05
        self._live = np.column_stack((centers, np.full((len(i), 2), .025)))

    def blocked(self, x, y, yaw, q0, q1=None):
        """Return why the pose is blocked for any lift position in [q0, q1], else None."""
        q1 = q0 if q1 is None else q1
        if not all(map(math.isfinite, (x, y, yaw, q0, q1))):
            return 'non-finite pose or lift position'
        q0, q1 = sorted((float(np.clip(q0, self.q_min, self.q_max)),
                         float(np.clip(q1, self.q_min, self.q_max))))
        c, s = math.cos(yaw), math.sin(yaw)
        rotation = np.array([[c, -s], [s, c]])
        absolute = abs(rotation)
        position = np.array([x, y])
        for part in self.components:
            lift = part['moving']
            z0 = part['z'][0] + (q0 if lift else 0.)
            z1 = part['z'][1] + (q1 if lift else 0.)
            center = position + rotation @ part['center']
            reach = absolute @ part['half']
            low, high = center - reach, center + reach
            if (low < self.origin).any() or (high > self.top).any():
                return f"{part['name']} outside map"
            boxes = part['boxes']
            for group, labels in ((boxes, part['names']), (self._live, None)):
                if not len(group):
                    continue
                overlap = box_overlaps(center, part['half'], yaw, group)
                if labels is not None:
                    overlap &= (boxes[:, 4] <= z1) & (boxes[:, 5] >= z0)
                hits = np.flatnonzero(overlap)
                if hits.size:
                    return f"{part['name']} intersects " + (
                        labels[hits[0]] if labels is not None else 'a live obstacle')
        return None

    def rail_sweep_blocked(self, x, y, yaw, p0=None, p1=None, position_at_zero=0.):
        """Check vertical travel between two stroke positions (metres), full stroke by default."""
        q0 = self.q_min if p0 is None else p0 - position_at_zero
        q1 = self.q_max if p1 is None else p1 - position_at_zero
        return self.blocked(x, y, yaw, min(q0, q1), max(q0, q1))
