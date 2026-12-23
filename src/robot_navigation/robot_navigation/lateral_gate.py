# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Keep the base facing where it drives: lateral travel only in a few named places."""

import math

import numpy as np

# The camera sees 90 degrees ahead and nothing to the sides or behind, so a sideways move is
# blind. These are provisional simulation values, not measured hardware numbers.
LATERAL_CAP = 0.05
STILL_SECONDS = 1.5
STOPPED_MOVE = 0.02
STOPPED_TURN = math.radians(1.0)
BODY_HALF = 0.27
TIGHT_CLEARANCE = 0.25
LETHAL = 100
CAMERA_FORWARD = 0.3075
VIEW_RANGE = 4.0
VIEW_HALF_ANGLE = math.radians(40.0)


def zones_from_layout(spec, mill, pad=0.6):
    """Return world rectangles (x0, y0, x1, y1) where lateral travel is allowed."""
    from robot_simulation.layout import point_world, to_world
    zones = [tuple(float(v) for v in mill)]
    for name, rectangle in spec.get('openings', {}).items():
        if not name.startswith('corner_cut'):
            x0, y0, x1, y1 = to_world(rectangle)
            zones.append((x0 - pad, y0 - pad, x1 + pad, y1 + pad))
    for east, north, width in spec.get('doorways', []):
        x, y = point_world((east, north))
        reach = max(width / 2, 1.0) + pad
        zones.append((x - reach, y - reach, x + reach, y + reach))
    return zones


def in_zones(x, y, zones):
    """Return whether the point lies inside any allowed rectangle."""
    return any(x0 <= x <= x1 and y0 <= y <= y1 for x0, y0, x1, y1 in zones)


def is_tight(data, width, height, resolution, origin, pose, half=BODY_HALF,
             clearance=TIGHT_CLEARANCE):
    """Return whether a lethal cell lies within the clearance of the square body."""
    x, y, yaw = pose
    reach = half * math.sqrt(2) + clearance + resolution
    c0 = max(0, int((x - reach - origin[0]) / resolution))
    c1 = min(width, int((x + reach - origin[0]) / resolution) + 1)
    r0 = max(0, int((y - reach - origin[1]) / resolution))
    r1 = min(height, int((y + reach - origin[1]) / resolution) + 1)
    if c0 >= c1 or r0 >= r1:
        return False
    rows, cols = np.nonzero(data[r0:r1, c0:c1] >= LETHAL)
    if not len(rows):
        return False
    dx = origin[0] + (cols + c0 + 0.5) * resolution - x
    dy = origin[1] + (rows + r0 + 0.5) * resolution - y
    c, s = math.cos(yaw), math.sin(yaw)
    bx, by = c * dx + s * dy, -s * dx + c * dy
    gap = np.hypot(np.maximum(np.abs(bx) - half, 0.0), np.maximum(np.abs(by) - half, 0.0))
    return bool((gap < clearance).any())


def scan_points(ranges, angle_min, increment, pose):
    """Return finite scan returns in the odom frame, from the camera mount at the front."""
    x, y, yaw = pose
    r = np.asarray(ranges, dtype=float)
    angles = angle_min + increment * np.arange(len(r))
    keep = np.isfinite(r) & (r > 0.25) & (r <= VIEW_RANGE)
    r, angles = r[keep], angles[keep] + yaw
    ox, oy = x + CAMERA_FORWARD * math.cos(yaw), y + CAMERA_FORWARD * math.sin(yaw)
    return np.column_stack((ox + r * np.cos(angles), oy + r * np.sin(angles)))


def _unmatched(points, other, pose, tolerance):
    """Count points inside this pose's view that have no neighbour in the other frame."""
    if not len(points):
        return 0, 0
    x, y, yaw = pose
    dx, dy = points[:, 0] - x, points[:, 1] - y
    forward = math.cos(yaw) * dx + math.sin(yaw) * dy - CAMERA_FORWARD
    left = -math.sin(yaw) * dx + math.cos(yaw) * dy
    visible = ((np.hypot(forward, left) <= VIEW_RANGE)
               & (np.abs(np.arctan2(left, forward)) <= VIEW_HALF_ANGLE))
    seen = points[visible]
    if not len(seen):
        return 0, 0
    if not len(other):
        return len(seen), len(seen)
    gaps = np.hypot(seen[:, None, 0] - other[None, :, 0], seen[:, None, 1] - other[None, :, 1])
    return int((gaps.min(axis=1) > tolerance).sum()), len(seen)


def scene_moved(before, before_pose, after, after_pose, tolerance=0.15, minimum=5,
                fraction=0.05):
    """Return whether returns inside both views appeared or vanished between two frames."""
    appeared, seen_after = _unmatched(after, before, before_pose, tolerance)
    vanished, seen_before = _unmatched(before, after, after_pose, tolerance)
    total = seen_after + seen_before
    return total > 0 and appeared + vanished >= minimum and (
        appeared + vanished >= fraction * total)


class LateralGate:
    """Clip sideways speed outside the allowed places; hold until a tight scene stays still."""

    def __init__(self, zones, cap=LATERAL_CAP, hold=STILL_SECONDS):
        """Store the allowed rectangles, the sideways nudge cap and the still time."""
        self.zones = list(zones)
        self.cap = cap
        self.hold = hold

    def apply(self, vx, vy, wz, pose, tight, still_for):
        """Return (vx, vy, wz, reason) for one command; reason is '' when unchanged."""
        if abs(vy) <= self.cap:
            return vx, vy, wz, ''
        clipped = math.copysign(self.cap, vy)
        if pose is None:
            return vx, clipped, wz, 'pose unknown'
        if in_zones(pose[0], pose[1], self.zones):
            return vx, vy, wz, ''
        if tight:
            if still_for >= self.hold:
                return vx, vy, wz, ''
            # Stop translating but keep turning: the base turns into position while it waits.
            return 0.0, 0.0, wz, 'tight space, waiting for a still scene'
        return vx, clipped, wz, 'sideways travel outside the allowed places'
