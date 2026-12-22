# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Build the walls and floor of a hand-drawn layout around the fixed lab room."""

import math
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import numpy as np
from robot_simulation.fitout import (
    add_liner, add_mat, add_notice, BUILDERS, Local,
)
from robot_simulation.furnishing import footprint, make_item, top_of
from robot_simulation.hallway import (
    box, cmu_uv, FLOOR, floor_uv, local_material, oriented_box, textured_box, WALL,
)
from robot_simulation.props import (
    add_cartons, add_edm, add_electrical_box, add_extinguisher_case, add_machine, add_models,
    add_sign, add_solid_boxes, add_wrapped_crate, model_yaw,
)
import yaml

# World position of the lab door's centre on the lab's outside west wall face. Plan
# (east, north) maps to world (-north - X, east - Y) so plan west becomes lab south.
DOOR_WORLD = (-1.75, -2.22)
# The lab room in plan coordinates: its walls are the lab's own, so no extra wall is added.
LAB_PLAN = (0.0, -3.6, 4.4, 1.85)
# Names the SDF writer uses to give these visuals special materials.
GLASS, PANEL, CEILING = 'layout_glass', 'layout_light', 'layout_ceiling'
TRIM, DOOR, PILLAR = 'layout_trim', 'layout_door', 'layout_pillar'
# Where the lab's own door sits (world centre of its leaf), its leaf thickness and width.
DOOR_REF = np.array([-1.75, -2.019])
DOOR_LEAF, DOOR_WIDTH = 0.05, 1.0
GLASS_THICKNESS = 0.02
PANEL_SIZE = (1.2, 0.3, 0.05)
CEILING_Z = 3.0
CEILING_THICKNESS = 0.04
CEILING_OVERHANG = 0.1
CEILING_TILE = 1.2
HALL_LIGHT_SPACING = 4.0
# The hallway tile: 1 ft squares on the diagonal, so the texture repeats every 1 ft * sqrt(2).
TILE_PERIOD = 0.3048 * math.sqrt(2)
TILE_TOP = 0.002
CONCRETE_TOP = 0.004
# The extinguisher itself is the Fuel mesh at this scale, so it fits a shallow case.
EXTINGUISHER_SCALE = 0.7


def load_layout(worlds, name):
    """Read a named layout from the package's layouts folder."""
    path = Path(worlds).resolve().parent / 'layouts' / f'{name}.yaml'
    if not path.is_file():
        raise FileNotFoundError(f'Unknown lab layout {name!r}: no {path}')
    spec = yaml.safe_load(path.read_text())
    for i, cut in enumerate(spec.get('corner_cuts', [])):
        spec['openings'][f'corner_cut_{i}'] = cut['square']
        spec['walls'][f'corner_cut_{i}'] = {'closed': False, 'mitre': True,
                                            'points': cut['line']}
    return spec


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


def walkers(spec):
    """Return the layout's walking people as dicts of world waypoints, speed and start."""
    result = []
    for walker in spec.get('walkers', []):
        route = spec['routes'][walker['route']]
        points = [(*point_world(p[:2]), *p[2:]) for p in route]
        result.append({'points': points, 'speed': walker.get('speed', 1.2),
                       'start': walker.get('start', 0.0)})
    return result


def furnishings(spec, solid_only=False):
    """Return placed furniture: room, world (x, y, yaw), primitives and plan footprint corners."""
    placed = []
    for room, items in spec.get('furnishings', {}).items():
        if solid_only and room not in spec.get('solid_rooms', []):
            continue
        for item in items:
            parts = make_item(item)
            theta = math.radians(item['facing'] - 90)
            x0, y0, x1, y1 = footprint(parts)
            c, s = math.cos(theta), math.sin(theta)
            corners = [(item['at'][0] + c * x - s * y, item['at'][1] + s * x + c * y)
                       for x in (x0, x1) for y in (y0, y1)]
            x, y = point_world(item['at'])
            placed.append({'room': room, 'item': item, 'parts': parts, 'corners': corners,
                           'world': (float(x), float(y), theta + math.pi / 2)})
    return placed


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
    """
    Return (start, end, start_extension, end_extension) in the world for every wall line.

    The extensions close joints: closed lines are mitred, open lines extend half a wall
    thickness into whatever they meet unless the line is marked flush.
    """
    t = spec['wall_thickness']
    segments = []
    for line in spec.get('walls', {}).values():
        points = [point_world(p) for p in line['points']]
        pairs = list(zip(points, points[1:]))
        if line['closed']:
            pairs.append((points[-1], points[0]))
        ends = [[0.0, 0.0] for _ in pairs]
        if line['closed']:
            for i in range(len(pairs)):
                a, b = pairs[i - 1], pairs[i]
                d1, d2 = (a[1] - a[0]) / np.linalg.norm(a[1] - a[0]), \
                    (b[1] - b[0]) / np.linalg.norm(b[1] - b[0])
                turn = math.acos(float(np.clip(d1 @ d2, -1, 1)))
                ends[i - 1][1] = ends[i][0] = t / 2 * math.tan(turn / 2)
        elif line.get('mitre'):
            # A 45 degree chamfer meets its walls at a 45 degree turn: reach just to their faces.
            ends[0][0] = ends[-1][1] = t / 2 * math.tan(math.pi / 8)
        elif not line.get('flush'):
            ends[0][0] = ends[-1][1] = t / 2
        segments.extend((a, b, e[0], e[1]) for (a, b), e in zip(pairs, ends))
    return segments


def cut_spans(spec, segments):
    """Snap windows, doors and doorways to wall segments as {index: [(s0, s1, kind)]}."""
    spans = {}
    door = spec.get('door_width', 1.0)
    for kind, key in (('window', 'windows'), ('door', 'doors'), ('doorway', 'doorways')):
        for item in spec.get(key, []):
            east, north, width = (item + [door])[:3]
            point = point_world((east, north))
            best = None
            for index, (a, b, _, _) in enumerate(segments):
                along = b - a
                length = np.linalg.norm(along)
                s = float(np.clip((point - a) @ along / length, 0, length))
                distance = np.linalg.norm(a + along / length * s - point)
                if best is None or distance < best[0]:
                    best = (distance, index, s, length)
            distance, index, s, length = best
            if distance > 0.2 or s - width / 2 < 0.05 or s + width / 2 > length - 0.05:
                raise ValueError(f'{kind} at {tuple(item)} does not fit a wall line')
            spans.setdefault(index, []).append((s - width / 2, s + width / 2, kind))
    return {i: sorted(v) for i, v in spans.items()}


def window_spans(spec, segments):
    """Return only the windows from cut_spans, as {index: [(s0, s1)]}."""
    spans = {}
    for index, cuts in cut_spans(spec, segments).items():
        windows = [(s0, s1) for s0, s1, kind in cuts if kind == 'window']
        if windows:
            spans[index] = windows
    return spans


def _slab_uv(start, half, mid_z):
    """Return a cmu mapping for a wall piece along its local x axis."""
    def uv(point, normal):
        along = point[0] if abs(normal[0]) < .5 else point[1]
        return (start + half + along) / 1.6, .75 + (mid_z + point[2]) / 12
    return uv


def _wall_piece(link, assets, output, segment, s0, s1, z0, z1, thickness, name=None):
    """Add one collision and one textured visual for a wall segment between s0 and s1."""
    a, b = segment[0], segment[1]
    direction = (b - a) / np.linalg.norm(b - a)
    yaw = math.atan2(direction[1], direction[0])
    centre = a + direction * (s0 + s1) / 2
    size = np.array([s1 - s0, thickness, z1 - z0])
    mid = (z0 + z1) / 2
    middle = np.array([*centre, mid])
    if name:
        oriented_box(link, 'collision', middle, size, yaw, WALL)
        oriented_box(link, 'visual', middle, size, yaw, name)
        return
    oriented_box(link, 'collision', middle, size, yaw, WALL)
    textured_box(link, assets, output, 'visual', -size / 2, size / 2, 'cmu',
                 _slab_uv(s0, (s1 - s0) / 2, mid), center=middle, yaw=yaw)


def _door_leaf(link, segment, s, door, inside, height):
    """Place the lab's own closed door at distance s along a wall, its panel side facing out."""
    a, b = segment[0], segment[1]
    centre = a + (b - a) / np.linalg.norm(b - a) * s
    # The door model's local +y is its proud panel side and +x runs along the wall.
    d = np.array([inside[1], -inside[0]])
    yaw = math.atan2(d[1], d[0])
    rotation = np.array([[d[0], -d[1]], [d[1], d[0]]])
    for filename, position in door:
        if position is None:   # The mesh is baked in lab coordinates.
            point, z = centre - rotation @ DOOR_REF, 0.0
        else:
            point, z = centre + rotation @ (position[:2] - DOOR_REF), position[2]
        item = ET.SubElement(link, 'visual', name=DOOR)
        ET.SubElement(item, 'origin', xyz=f'{point[0]:.5f} {point[1]:.5f} {z}',
                      rpy=f'0 0 {yaw:.6f}')
        ET.SubElement(ET.SubElement(item, 'geometry'), 'mesh', filename=filename)
    oriented_box(link, 'collision', np.array([*centre, height / 2]),
                 (DOOR_WIDTH, DOOR_LEAF, height), yaw, WALL)


def add_lines(link, assets, output, spec, door=None):
    """Add the explicit wall lines, cutting windows, doors and doorways through them."""
    t, height = spec['wall_thickness'], spec['wall_height']
    sill, head = spec.get('window_sill', 0.9), spec.get('window_head', 2.1)
    door_h = spec.get('door_height', 2.14)
    segments = wall_segments(spec)
    cuts = cut_spans(spec, segments)
    outline = np.mean([point_world(p) for p in spec['walls']['outline']['points']], axis=0)
    for index, segment in enumerate(segments):
        length = float(np.linalg.norm(segment[1] - segment[0]))
        cursor = -segment[2]
        for s0, s1, kind in cuts.get(index, []) + [(length + segment[3],) * 2 + ('end',)]:
            if s0 > cursor + 1e-6:
                _wall_piece(link, assets, output, segment, cursor, s0, 0, height, t)
            if kind == 'window':
                _wall_piece(link, assets, output, segment, s0, s1, 0, sill, t)
                _wall_piece(link, assets, output, segment, s0, s1, head, height, t)
                _wall_piece(link, assets, output, segment, s0, s1, sill, head, GLASS_THICKNESS,
                            GLASS)
                bar, deep = spec.get('window_frame', 0.05), t + 0.04
                for lo, hi, z0, z1 in ((s0, s1, sill, sill + bar), (s0, s1, head - bar, head),
                                       (s0, s0 + bar, sill, head), (s1 - bar, s1, sill, head)):
                    _wall_piece(link, assets, output, segment, lo, hi, z0, z1, deep, TRIM)
            elif kind in ('door', 'doorway'):
                _wall_piece(link, assets, output, segment, s0, s1, door_h, height, t)
                _wall_piece(link, assets, output, segment, s0, s1, door_h - .05, door_h,
                            t + .04, TRIM)
                if kind == 'door' and door:
                    a, b = segment[0], segment[1]
                    normal = np.array([-(b - a)[1], (b - a)[0]])
                    normal /= np.linalg.norm(normal)
                    mid = (a + b) / 2
                    # Face the hallway: the panel stands 1 cm proud of its frame there, so
                    # the two do not share a surface and flicker.
                    outward = -normal if normal @ (outline - mid) > 0 else normal
                    _door_leaf(link, segment, (s0 + s1) / 2, door, outward, door_h)
            cursor = max(cursor, s1)


def add_headers(link, assets, output, spec):
    """Add a lintel and a trim strip over each door-type opening at the lab's door height."""
    door_h, height = spec.get('door_height', 2.14), spec['wall_height']
    for name in spec.get('headers', []):
        x0, y0, x1, y1 = to_world(spec['openings'][name])
        box(link, 'collision', (x0, y0, door_h), (x1, y1, height), WALL)
        textured_box(link, assets, output, 'visual', (x0, y0, door_h), (x1, y1, height),
                     'cmu', cmu_uv)
        box(link, 'visual', (x0 - .01, y0 - .01, door_h - .05), (x1 + .01, y1 + .01, door_h),
            TRIM)


def add_pillars(link, spec):
    """Add round pillars as a cylinder collision and a plain cylinder visual."""
    for pillar in spec.get('pillars', []):
        radius, height = pillar['diameter'] / 2, spec['wall_height']
        origin = ' '.join(f'{v:.5f}' for v in (*point_world(pillar['center']), height / 2))
        for kind, name in (('collision', WALL), ('visual', PILLAR)):
            item = ET.SubElement(link, kind, name=name)
            ET.SubElement(item, 'origin', xyz=origin, rpy='0 0 0')
            ET.SubElement(ET.SubElement(item, 'geometry'), 'cylinder', radius=str(radius),
                          length=str(height))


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


def offset_polygon(points, distance):
    """Grow a simple polygon outward by a distance, mitring every corner."""
    points = np.asarray(points, float)
    area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(points, np.roll(points, -1, 0)))
    sign = 1 if area > 0 else -1   # Counter-clockwise polygons have outward normals on the right.
    grown = []
    for i in range(len(points)):
        d1 = points[i] - points[i - 1]
        d2 = points[(i + 1) % len(points)] - points[i]
        d1, d2 = d1 / np.linalg.norm(d1), d2 / np.linalg.norm(d2)
        n1, n2 = sign * np.array([d1[1], -d1[0]]), sign * np.array([d2[1], -d2[0]])
        grown.append(points[i] + distance * (n1 + n2) / (1 + n1 @ n2))
    return np.array(grown)


CORNER_LIFT = 0.002


def add_ceiling(link, assets, output, polygon, count, grow=0.0, lift=0.0):
    """
    Add a visual-only ceiling slab over a world polygon, optionally overhanging the walls.

    The slab is solid so nothing poking up through it, such as light panels, shows from above.
    """
    local_material(assets, output, 'ceiling')
    polygon = offset_polygon(polygon, grow) if grow else np.asarray(polygon, float)
    n = len(polygon)
    lines = ['mtllib ceiling.mtl', 'usemtl ceiling', 'vn 0 0 1', 'vn 0 0 -1']
    for z in (CEILING_Z + lift, CEILING_Z + lift + CEILING_THICKNESS):
        for x, y in polygon:
            lines.append(f'v {x:.5f} {y:.5f} {z}')
            lines.append(f'vt {x / CEILING_TILE:.5f} {y / CEILING_TILE:.5f}')
    for i, j, k in triangulate(polygon):
        # Bottom vertices are 1..n, top vertices n + 1..2n.
        lines.append(f'f {n + i + 1}/{n + i + 1}/1 {n + j + 1}/{n + j + 1}/1 '
                     f'{n + k + 1}/{n + k + 1}/1')
        lines.append(f'f {i + 1}/{i + 1}/2 {k + 1}/{k + 1}/2 {j + 1}/{j + 1}/2')
    for i in range(n):
        j = (i + 1) % n
        # Side faces, both ways round so winding does not matter.
        for quad in ((i, j, n + j, n + i), (n + i, n + j, j, i)):
            lines.append('f ' + ' '.join(f'{v + 1}/{v + 1}/1' for v in quad))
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
    add_ceiling(link, assets, output, outline, 0, CEILING_OVERHANG)
    for east, north in spec.get('lights', []):
        add_panel(link, east, north)
    if not everywhere:
        return
    for count, (name, rectangle) in enumerate(spec['spaces'].items(), 1):
        x0, y0, x1, y1 = to_world(rectangle)
        # The block's rectangle also roofs its chamfer corners and notch, which the outline
        # ceiling leaves open. It sits 2 mm higher so it does not fight the room ceilings.
        lift = CORNER_LIFT if name == 'inner_block' else 0.0
        add_ceiling(link, assets, output, [(x0, y0), (x1, y0), (x1, y1), (x0, y1)], count,
                    lift=lift)
        if name != 'inner_block':
            for east, north in hall_lights(rectangle):
                add_panel(link, east, north)
    # The lobbies' cut corners are floor outside every space rectangle, so roof them too.
    first = len(spec['spaces']) + 1
    for count, cut in enumerate(spec.get('corner_cuts', []), first):
        add_ceiling(link, assets, output, cut_polygon(spec, cut), count)


def solid_furnishings(spec):
    """Return (x, y, z, size_x, size_y, size_z, yaw) boxes for furniture in the open rooms."""
    boxes = []
    for placed in furnishings(spec, solid_only=True):
        x, y, yaw = placed['world']
        x0, y0, x1, y1 = footprint(placed['parts'])
        height = top_of(placed['parts'])
        mx, my = (x0 + x1) / 2, (y0 + y1) / 2
        c, s = math.cos(yaw), math.sin(yaw)
        boxes.append((x + c * mx - s * my, y + s * mx + c * my, height / 2, x1 - x0, y1 - y0,
                      height, yaw))
    return boxes


def add_props(link, spec):
    """
    Add the solid machines and carton stacks listed under props, given in plan coordinates.

    Return the cartons' (low, high) world boxes and the Fuel models' (name, x, y, yaw) poses.
    The caller draws both with their meshes. Everything solid gets its collision here.
    """
    cartons = []
    for prop in spec.get('props', []):
        rect = to_world(prop['rect'])
        if prop['type'] == 'wrapped':
            add_wrapped_crate(link, rect, prop['height'])
        elif prop['type'] in ('machine', 'edm'):
            east, north = prop['front']
            if prop['type'] == 'machine':
                add_machine(link, rect, prop['height'], (-north, east))
            else:
                add_edm(link, rect, (-north, east))
        else:
            layers = [(sn, se, h, -on, oe) for se, sn, h, oe, on in prop['layers']]
            cartons += add_cartons(link, rect, layers)
    for item in spec.get('electrical_boxes', []):
        east, north = item['normal']
        add_electrical_box(link, point_world(item['at']), (-north, east))
    models = []
    for item in spec.get('models', []):
        x, y = point_world(item['at'])
        # A plan heading gains 90 degrees in the world (plan east is world +y).
        heading = math.radians(item['facing']) + math.pi / 2
        models.append((item['model'], float(x), float(y), model_yaw(item['model'], heading)))
    add_models(link, models)
    add_solid_boxes(link, solid_furnishings(spec))
    models += add_extinguisher_cases(link, spec)
    return cartons, models


def _case_geometry(item):
    """Return the face point, plan normal, axes and size numbers of an extinguisher case."""
    face = np.array(item['at'], float)
    normal = np.array(item['normal'], float)
    return (face, normal, 0 if abs(normal[0]) > .5 else 1, item.get('width', 0.34),
            item.get('sill', 0.45), item.get('top', 1.15), item.get('depth', 0.085),
            item.get('proud', 0.08))


def case_wall_pieces(rect, item):
    """
    Split a plan wall rectangle around an extinguisher niche.

    Return (plan rectangle, z0, z1) pieces covering the wall except the niche, or None when
    the niche is not in this rectangle.
    """
    face, normal, k, width, sill, top, depth, _ = _case_geometry(item)
    a = 1 - k
    inside = face - normal * 0.03
    if not (rect[0] < inside[0] < rect[2] and rect[1] < inside[1] < rect[3]):
        return None
    height = 3.0
    lo, hi = rect[:2], rect[2:]

    def piece(a0, a1, n0, n1, z0, z1):
        r = [0.0] * 4
        r[a], r[a + 2] = a0, a1
        r[k], r[k + 2] = n0, n1
        return tuple(r), z0, z1

    c0, c1 = face[a] - width / 2, face[a] + width / 2
    # The niche cuts into the wall from the face by depth; the back piece is what remains.
    inner = face[k] - normal[k] * depth
    n_lo, n_hi = sorted((face[k], inner))
    back = (lo[k], n_lo) if normal[k] > 0 else (n_hi, hi[k])
    pieces = [piece(lo[a], c0, lo[k], hi[k], 0, height), piece(c1, hi[a], lo[k], hi[k], 0, height),
              piece(c0, c1, lo[k], hi[k], 0, sill), piece(c0, c1, lo[k], hi[k], top, height),
              piece(c0, c1, back[0], back[1], sill, top)]
    return [p for p in pieces if p[0][2] - p[0][0] > 1e-6 and p[0][3] - p[0][1] > 1e-6
            and p[2] - p[1] > 1e-6]


def add_extinguisher_cases(link, spec):
    """Add each wall case's frame and glass, and return the extinguisher's Fuel placements."""
    placed = []
    for item in spec.get('extinguisher_cases', []):
        face, normal, k, width, sill, top, depth, proud = _case_geometry(item)
        world_face = point_world(face)
        world_normal = np.array([-normal[1], normal[0]])
        add_extinguisher_case(link, world_face, world_normal, width, sill, top, depth, proud)
        tangent = np.array([-world_normal[1], world_normal[0]])
        # The mesh's long side (valve and hose) runs along the wall, centred in the case.
        origin = np.asarray(world_face) - tangent * 0.06 * EXTINGUISHER_SCALE / 0.7
        yaw = math.atan2(-tangent[0], tangent[1])
        placed.append(('FireExtinguisher', float(origin[0]), float(origin[1]), yaw, sill,
                       EXTINGUISHER_SCALE))
    return placed


def add_fitouts(link, assets, output, spec, props_dir):
    """
    Dress a sealed room from the layout's fitout block, drawn only, and return Fuel placements.

    The room gets a wall liner, boards, a mat, framed pictures, procedural furniture and Fuel
    meshes with z and scale. Nothing here is solid: nobody can enter the room.
    """
    fit = spec.get('fitout')
    if not fit or props_dir is None:
        return []
    textures = Path(props_dir)
    add_liner(link, assets, output, fit['room'], spec['wall_height'],
              to_world(spec['rooms'][fit['room']]), textures)
    if 'mat' in fit:
        add_mat(link, assets, output, to_world(fit['mat']), textures)
    for notice in fit.get('notices', []):
        east, north = notice['normal']
        add_notice(link, assets, output, notice['art'], point_world(notice['at']),
                   (-north, east), notice['width'], notice['z'][0], notice['z'][1], textures)
    for item in fit.get('items', []):
        x, y = point_world(item['at'])
        yaw = math.radians(item.get('facing', 0.0)) + math.pi / 2
        BUILDERS[item['item']](Local(link, (x, y), yaw), item)
    placed = []
    for item in fit.get('models', []):
        x, y = point_world(item['at'])
        placed.append((item['model'], float(x), float(y),
                       math.radians(item.get('facing', 0.0)) + math.pi / 2,
                       item.get('z', 0.0), item.get('scale', 1.0)))
    return placed


def add_wall_doors(link, spec, door):
    """Mount the lab's closed door, trim and a sign on a wall face with nothing behind it."""
    door_h = spec.get('door_height', 2.14)
    for item in spec.get('wall_doors', []):
        face = np.array(item['at'], float)
        ne, nn = item['normal']
        # 'at' is on the wall face. Nothing is cut behind it, so the door stands against the
        # face: its back plate (2 cm behind its middle) touches the wall.
        mid = face + np.array([ne, nn]) * 0.021
        along = np.array([nn, -ne])
        world_normal = np.array([-nn, ne], float)
        if door:
            segment = (point_world(mid - along), point_world(mid + along))
            _door_leaf(link, segment, 1.0, door, world_normal, door_h)
        # A trim strip sits on top of the door, clear of its meshes so no faces coincide, from
        # the wall face out to just past the panel's front.
        face_depth, reach = 0.0, 0.06
        ex = (DOOR_WIDTH / 2 + .03) * abs(nn) + (face_depth + reach) / 2 * abs(ne)
        ny = (DOOR_WIDTH / 2 + .03) * abs(ne) + (face_depth + reach) / 2 * abs(nn)
        centre = face + np.array([ne, nn]) * (face_depth + reach) / 2
        x0, y0, x1, y1 = to_world((centre[0] - ex, centre[1] - ny,
                                   centre[0] + ex, centre[1] + ny))
        box(link, 'visual', (x0, y0, door_h + .002), (x1, y1, door_h + .05), TRIM)
        if 'sign_offset' in item:
            add_sign(link, point_world(face + along * item['sign_offset']), world_normal)


def tile_material(output, texture):
    """Write the hallway tile material beside the generated meshes, with its texture."""
    target = output / 'hall_tile.mtl'
    if target.exists():
        return
    shutil.copyfile(texture, output / 'hall_tile.png')
    target.write_text('newmtl hall_tile\nKd 1 1 1\nKa 0 0 0\nKs 0 0 0\nd 1\nPr 0.45\nPm 0\n'
                      'map_Kd hall_tile.png\n')


def tile_uv(point, normal):
    """Map a floor point to the diagonal tile texture by world position."""
    return point[0] / TILE_PERIOD, point[1] / TILE_PERIOD


def cut_polygon(spec, cut):
    """Return the world polygon of the free side of a chamfered corner."""
    e0, n0, e1, n1 = cut['square']
    a, b = (np.array(p, float) for p in cut['line'])
    corners = [(e0, n0), (e1, n0), (e1, n1), (e0, n1)]
    spaces = list(spec['spaces'].values())

    def touches(point):
        return any(r[0] - 1e-6 <= point[0] <= r[2] + 1e-6
                   and r[1] - 1e-6 <= point[1] <= r[3] + 1e-6 for r in spaces)

    def side(point):
        # Signed distance from the diagonal.
        return float(np.cross(b - a, np.asarray(point) - a) / np.linalg.norm(b - a))

    free = [c for c in corners if touches(c) and abs(side(c)) > 0.1]
    if len(free) != 1:
        raise ValueError(f'Cannot tell which side of corner cut {cut} is free')
    sign = math.copysign(1.0, side(free[0]))
    # Clip the square to the free side of the diagonal (Sutherland-Hodgman, one edge).
    polygon = []
    for p, q in zip(corners, corners[1:] + corners[:1]):
        sp, sq = side(p) * sign, side(q) * sign
        if sp >= 0:
            polygon.append(np.array(p, float))
        if (sp >= 0) != (sq >= 0):
            t = sp / (sp - sq)
            polygon.append(np.array(p, float) + t * (np.array(q, float) - np.array(p, float)))
    return [point_world(p) for p in polygon]


def add_cut_floor(link, assets, output, spec, cut, tiled=False):
    """Floor only the free side of a chamfered corner, so none shows outside its diagonal."""
    material, uv, z = ('hall_tile', tile_uv, TILE_TOP) if tiled else ('floor', floor_uv, 0)
    add_floor_polygon(link, assets, output, cut_polygon(spec, cut), material, uv, z,
                      'floor_cut')


def add_floor_polygon(link, assets, output, world, material, uv, z, prefix):
    """Add a flat textured floor visual over a world polygon (any simple outline)."""
    local_material(assets, output, material)
    lines = [f'mtllib {material}.mtl', f'usemtl {material}', 'vn 0 0 1', 'vn 0 0 -1']
    for x, y in world:
        lines.append(f'v {x:.5f} {y:.5f} {z}')
        lines.append('vt %.5f %.5f' % uv((x, y), (0, 0, 1)))
    for i, j, k in triangulate(world):
        lines.append(f'f {i + 1}/{i + 1}/1 {j + 1}/{j + 1}/1 {k + 1}/{k + 1}/1')
        lines.append(f'f {i + 1}/{i + 1}/2 {k + 1}/{k + 1}/2 {j + 1}/{j + 1}/2')
    path = output / f'{prefix}_{len(list(output.glob(prefix + "_*.obj")))}.obj'
    path.write_text('\n'.join(lines) + '\n')
    item = ET.SubElement(link, 'visual', name='floor')
    ET.SubElement(item, 'origin', xyz='0 0 0', rpy='0 0 0')
    ET.SubElement(ET.SubElement(item, 'geometry'), 'mesh', filename=str(path))


def add_layout(link, assets, output, spec, show_ceiling=False, door=None, tile=None,
               props_dir=None, roof=True):
    """
    Add textured walls, solids and floors to the URDF link; return carton and model poses.

    tile is the hallway tile texture; without it the hallways keep the concrete floor. props_dir is
    the folder of props and textures; without it the fit-out of the sealed room is skipped. With
    roof false no ceiling or light panel is added anywhere.
    """
    height = spec['wall_height']
    cases = spec.get('extinguisher_cases', [])
    for plan in wall_rectangles(spec) + list(spec['solids'].values()):
        x0, y0, x1, y1 = to_world(plan)
        box(link, 'collision', (x0, y0, 0), (x1, y1, height), WALL)
        pieces = next((p for p in (case_wall_pieces(plan, c) for c in cases) if p), None)
        for rect, z0, z1 in pieces or [(plan, 0, height)]:
            px0, py0, px1, py1 = to_world(rect)
            textured_box(link, assets, output, 'visual', (px0, py0, z0), (px1, py1, z1),
                         'cmu', cmu_uv)
    add_lines(link, assets, output, spec, door)
    add_headers(link, assets, output, spec)
    add_pillars(link, spec)
    props = add_props(link, spec)
    add_wall_doors(link, spec, door)
    tiled = set(spec.get('tile_floors', [])) if tile and Path(tile).is_file() else set()
    if tiled:
        tile_material(output, tile)
    for name, plan in list(spec['spaces'].items()) + list(spec['openings'].items()):
        x0, y0, x1, y1 = to_world(plan)
        box(link, 'collision', (x0, y0, -.01), (x1, y1, 0), FLOOR)
        if name.startswith('corner_cut_'):
            continue
        if name in tiled:
            textured_box(link, assets, output, 'visual', (x0, y0, -.01), (x1, y1, TILE_TOP),
                         'hall_tile', tile_uv)
        else:
            textured_box(link, assets, output, 'visual', (x0, y0, -.01), (x1, y1, 0),
                         'floor', floor_uv)
    for cut in spec.get('corner_cuts', []):
        add_cut_floor(link, assets, output, spec, cut, bool(tiled))
    # The middle block's floor is a rectangle. Where its chamfers and notch cut the corners, the
    # rectangle is hallway, so it is tiled and the block's own outline is concrete on top.
    if tiled:
        for line in spec.get('concrete_islands', []):
            outline = [point_world(p) for p in spec['walls'][line]['points']]
            add_floor_polygon(link, assets, output, outline, 'floor', floor_uv, CONCRETE_TOP,
                              'floor_island')
    if roof:
        add_ceilings(link, assets, output, spec, show_ceiling)
    cartons, models = props
    return cartons, models + add_fitouts(link, assets, output, spec, props_dir)
