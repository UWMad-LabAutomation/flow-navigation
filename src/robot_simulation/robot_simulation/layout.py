# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Build the walls and floor of a hand-drawn layout around the fixed lab room."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from robot_simulation.hallway import (
    box, cmu_uv, FLOOR, floor_uv, local_material, oriented_box, textured_box, WALL,
)
import yaml

# World position of the lab door's centre on the lab's outside west wall face. Plan
# (east, north) maps to world (-north - X, east - Y) so plan west becomes lab south.
DOOR_WORLD = (-1.75, -2.22)
# The lab room in plan coordinates: its walls are the lab's own, so no extra wall is added.
LAB_PLAN = (0.0, -3.6, 4.4, 1.85)
# Names the SDF writer uses to give these visuals special materials.
GLASS, PANEL, CEILING = 'layout_glass', 'layout_light', 'layout_ceiling'
GLASS_THICKNESS = 0.02
PANEL_SIZE = (1.2, 0.3, 0.05)
CEILING_Z = 3.0
CEILING_TILE = 1.2
HALL_LIGHT_SPACING = 4.0


def load_layout(worlds, name):
    """Read a named layout from the package's layouts folder."""
    path = Path(worlds).resolve().parent / 'layouts' / f'{name}.yaml'
    if not path.is_file():
        raise FileNotFoundError(f'Unknown lab layout {name!r}: no {path}')
    return yaml.safe_load(path.read_text())


def to_world(rectangle):
    """Rotate a plan rectangle (e0, n0, e1, n1) into world (x0, y0, x1, y1)."""
    e0, n0, e1, n1 = rectangle
    return (-n1 + DOOR_WORLD[0], e0 + DOOR_WORLD[1], -n0 + DOOR_WORLD[0], e1 + DOOR_WORLD[1])


def point_world(point):
    """Rotate a plan point (east, north) into the world."""
    return np.array([-point[1] + DOOR_WORLD[0], point[0] + DOOR_WORLD[1]])


def world_pose(pose):
    """Convert a plan (east, north, yaw) into a world (x, y, yaw)."""
    e, n, yaw = pose
    return (-n + DOOR_WORLD[0], e + DOOR_WORLD[1], yaw + math.pi / 2)


def default_people(spec):
    """Return the layout's default people as a 'x,y,yaw;...' launch string."""
    return ';'.join(','.join(f'{v:.4f}' for v in world_pose(p)) for p in spec.get('people', []))


def wall_rectangles(spec):
    """Return plan wall rectangles: the grown outline of every space minus floor and solids."""
    t = spec['wall_thickness']
    spaces = list(spec['spaces'].values())
    free = spaces + list(spec['openings'].values())
    grown = [(a - t, b - t, c + t, d + t) for a, b, c, d in spaces]
    blocked = list(spec['solids'].values()) + [LAB_PLAN]
    rectangles = free + grown + blocked
    xs = sorted({round(r[i], 4) for r in rectangles for i in (0, 2)})
    ys = sorted({round(r[i], 4) for r in rectangles for i in (1, 3)})
    cx = (np.array(xs[:-1]) + xs[1:]) / 2
    cy = (np.array(ys[:-1]) + ys[1:]) / 2

    def covered(rects):
        mask = np.zeros((len(cy), len(cx)), bool)
        for a, b, c, d in rects:
            mask |= ((cy[:, None] > b) & (cy[:, None] < d)
                     & (cx[None, :] > a) & (cx[None, :] < c))
        return mask

    wall = covered(grown) & ~covered(free) & ~covered(blocked)
    result, used = [], np.zeros_like(wall)
    for j in range(len(cy)):
        i = 0
        while i < len(cx):
            if not wall[j, i] or used[j, i]:
                i += 1
                continue
            k = i
            while k + 1 < len(cx) and wall[j, k + 1] and not used[j, k + 1]:
                k += 1
            rows = j
            while rows + 1 < len(cy) and wall[rows + 1, i:k + 1].all() \
                    and not used[rows + 1, i:k + 1].any():
                rows += 1
            used[j:rows + 1, i:k + 1] = True
            result.append((xs[i], ys[j], xs[k + 1], ys[rows + 1]))
            i = k + 1
    return result


def wall_segments(spec):
    """Return world (start, end) point pairs for every explicit wall line."""
    segments = []
    for line in spec.get('walls', {}).values():
        points = [point_world(p) for p in line['points']]
        pairs = list(zip(points, points[1:]))
        if line['closed']:
            pairs.append((points[-1], points[0]))
        segments.extend(pairs)
    return segments


def window_spans(spec, segments):
    """Snap each window to its nearest wall segment, returning {index: [(s0, s1)]} in metres."""
    spans = {}
    for east, north, width in spec.get('windows', []):
        point = point_world((east, north))
        best = None
        for index, (a, b) in enumerate(segments):
            along = b - a
            length = np.linalg.norm(along)
            s = float(np.clip((point - a) @ along / length, 0, length))
            distance = np.linalg.norm(a + along / length * s - point)
            if best is None or distance < best[0]:
                best = (distance, index, s, length)
        distance, index, s, length = best
        if distance > 0.2 or s - width / 2 < 0.1 or s + width / 2 > length - 0.1:
            raise ValueError(f'Window at {(east, north, width)} does not fit a wall line')
        spans.setdefault(index, []).append((s - width / 2, s + width / 2))
    return {i: sorted(v) for i, v in spans.items()}


def _slab_uv(start, half, mid_z):
    """Return a cmu mapping for a wall piece along its local x axis."""
    def uv(point, normal):
        along = point[0] if abs(normal[0]) < .5 else point[1]
        return (start + half + along) / 1.6, .75 + (mid_z + point[2]) / 12
    return uv


def _wall_piece(link, assets, output, a, b, s0, s1, z0, z1, thickness, name=None):
    """Add one collision and one textured visual for a wall segment between s0 and s1."""
    direction = (b - a) / np.linalg.norm(b - a)
    yaw = math.atan2(direction[1], direction[0])
    centre = a + direction * (s0 + s1) / 2
    size = np.array([s1 - s0, thickness, z1 - z0])
    mid = (z0 + z1) / 2
    middle = np.array([*centre, mid])
    if name:
        oriented_box(link, 'collision', middle, size, yaw, name)
        oriented_box(link, 'visual', middle, size, yaw, name)
        return
    oriented_box(link, 'collision', middle, size, yaw, WALL)
    textured_box(link, assets, output, 'visual', -size / 2, size / 2, 'cmu',
                 _slab_uv(s0, (s1 - s0) / 2, mid), center=middle, yaw=yaw)


def add_lines(link, assets, output, spec):
    """Add the explicit wall lines, cutting windows through them."""
    t, height = spec['wall_thickness'], spec['wall_height']
    sill, head = spec.get('window_sill', 0.9), spec.get('window_head', 2.1)
    segments = wall_segments(spec)
    windows = window_spans(spec, segments)
    for index, (a, b) in enumerate(segments):
        length = float(np.linalg.norm(b - a))
        cursor = -t / 2   # Extend a little so corners and T-junctions close.
        for s0, s1 in windows.get(index, []) + [(length + t / 2, length + t / 2)]:
            if s0 > cursor + 1e-6:
                _wall_piece(link, assets, output, a, b, cursor, s0, 0, height, t)
            if s1 > s0:
                _wall_piece(link, assets, output, a, b, s0, s1, 0, sill, t)
                _wall_piece(link, assets, output, a, b, s0, s1, head, height, t)
                _wall_piece(link, assets, output, a, b, s0, s1, sill, head, GLASS_THICKNESS,
                            GLASS)
            cursor = s1


def add_pillars(link, assets, output, spec):
    """Add square pillars as collision and textured visual."""
    for pillar in spec.get('pillars', []):
        size = pillar['size']
        yaw = math.radians(pillar['yaw_deg']) + math.pi / 2
        centre = np.array([*point_world(pillar['center']), spec['wall_height'] / 2])
        full = np.array([size, size, spec['wall_height']])
        oriented_box(link, 'collision', centre, full, yaw, WALL)
        textured_box(link, assets, output, 'visual', -full / 2, full / 2, 'cmu',
                     _slab_uv(0, size / 2, centre[2]), center=centre, yaw=yaw)


def triangulate(polygon):
    """Ear-clip a simple polygon of 2D points into index triples."""
    points = np.asarray(polygon, float)
    area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(points, np.roll(points, -1, 0)))
    remaining = list(range(len(points)))[::1 if area > 0 else -1]
    triangles = []

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    def inside(p, a, b, c):
        return cross(a, b, p) >= -1e-9 and cross(b, c, p) >= -1e-9 and cross(c, a, p) >= -1e-9

    while len(remaining) > 3:
        for k in range(len(remaining)):
            i, j, m = remaining[k - 1], remaining[k], remaining[(k + 1) % len(remaining)]
            if cross(points[i], points[j], points[m]) <= 1e-12:
                continue
            if any(inside(points[o], points[i], points[j], points[m])
                   for o in remaining if o not in (i, j, m)):
                continue
            triangles.append((i, j, m))
            remaining.pop(k)
            break
        else:
            raise ValueError('Cannot triangulate the ceiling outline')
    triangles.append(tuple(remaining))
    return triangles


def add_ceiling(link, assets, output, polygon, count):
    """Add a visual-only ceiling over a world polygon, seen from above and below."""
    local_material(assets, output, 'ceiling')
    lines = ['mtllib ceiling.mtl', 'usemtl ceiling', 'vn 0 0 1', 'vn 0 0 -1']
    for x, y in polygon:
        lines.append(f'v {x:.5f} {y:.5f} {CEILING_Z}')
        lines.append(f'vt {x / CEILING_TILE:.5f} {y / CEILING_TILE:.5f}')
    for i, j, k in triangulate(polygon):
        lines.append(f'f {i + 1}/{i + 1}/1 {j + 1}/{j + 1}/1 {k + 1}/{k + 1}/1')
        lines.append(f'f {i + 1}/{i + 1}/2 {k + 1}/{k + 1}/2 {j + 1}/{j + 1}/2')
    path = output / f'ceiling_{count}.obj'
    path.write_text('\n'.join(lines) + '\n')
    item = ET.SubElement(link, 'visual', name=CEILING)
    ET.SubElement(item, 'origin', xyz='0 0 0', rpy='0 0 0')
    ET.SubElement(ET.SubElement(item, 'geometry'), 'mesh', filename=str(path))


def add_panel(link, east, north):
    """Add a visual-only light panel hanging under the ceiling."""
    e, n = PANEL_SIZE[0] / 2, PANEL_SIZE[1] / 2
    x0, y0, x1, y1 = to_world((east - e, north - n, east + e, north + n))
    box(link, 'visual', (x0, y0, CEILING_Z - PANEL_SIZE[2]), (x1, y1, CEILING_Z), PANEL)


def hall_lights(rectangle):
    """Return light positions along the middle of a plan rectangle."""
    e0, n0, e1, n1 = rectangle
    along_east = (e1 - e0) >= (n1 - n0)
    length = (e1 - e0) if along_east else (n1 - n0)
    count = max(1, round(length / HALL_LIGHT_SPACING))
    return [((e0 + e1) / 2 + (((i + .5) / count - .5) * length if along_east else 0),
             (n0 + n1) / 2 + (0 if along_east else ((i + .5) / count - .5) * length))
            for i in range(count)]


def add_ceilings(link, assets, output, spec, everywhere):
    """Roof the middle rooms, and with everywhere also every other space, with light panels."""
    outline = [point_world(p) for p in spec['walls']['outline']['points']]
    add_ceiling(link, assets, output, outline, 0)
    for east, north in spec.get('lights', []):
        add_panel(link, east, north)
    if not everywhere:
        return
    for count, (name, rectangle) in enumerate(spec['spaces'].items(), 1):
        if name == 'inner_block':
            continue
        x0, y0, x1, y1 = to_world(rectangle)
        add_ceiling(link, assets, output, [(x0, y0), (x1, y0), (x1, y1), (x0, y1)], count)
        for east, north in hall_lights(rectangle):
            add_panel(link, east, north)


def add_layout(link, assets, output, spec, show_ceiling=False):
    """Add textured walls, solids and floors around the lab to the parsed URDF link."""
    height = spec['wall_height']
    for plan in wall_rectangles(spec) + list(spec['solids'].values()):
        x0, y0, x1, y1 = to_world(plan)
        box(link, 'collision', (x0, y0, 0), (x1, y1, height), WALL)
        textured_box(link, assets, output, 'visual', (x0, y0, 0), (x1, y1, height),
                     'cmu', cmu_uv)
    add_lines(link, assets, output, spec)
    add_pillars(link, assets, output, spec)
    for plan in list(spec['spaces'].values()) + list(spec['openings'].values()):
        x0, y0, x1, y1 = to_world(plan)
        box(link, 'collision', (x0, y0, -.01), (x1, y1, 0), FLOOR)
        textured_box(link, assets, output, 'visual', (x0, y0, -.01), (x1, y1, 0),
                     'floor', floor_uv)
    add_ceilings(link, assets, output, spec, show_ceiling)
