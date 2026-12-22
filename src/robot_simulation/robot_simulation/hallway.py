# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Open the lab door into a 1.5 m wide hallway with four turns and an open far end."""

from itertools import product
import re
import xml.etree.ElementTree as ET

import numpy as np

WIDTH = 1.5
THICKNESS = 0.1
WALL_HEIGHT = 2.0
# Inner and outer faces of the lab's south wall, and the door opening in it.
INNER_Y, OUTER_Y = -2.02, -2.22
DOOR_X = (-2.25, -1.25)
# Corner points of the hallway centerline, starting at the door.
CENTERLINE = (
    (-1.75, OUTER_Y), (-1.75, -3.97), (0.75, -3.97), (0.75, -6.22),
    (-2.6, -6.22), (-2.6, -8.47),
)
# Open floor around the outside of the hallway walls.
MARGIN = 2.0
FLOOR = 'hallway_floor'
WALL = 'hallway_wall'
# Door panel, its trim and handle, in the pinned lab assets.
_DOOR_PARTS = {
    'meshes/mill_static__c_8c6640ff.obj', 'meshes/mill_static__c_9ea3a8ff.obj',
    'meshes/chrome_box4.obj',
}
_WALL_MESH = 'meshes/wall_front.obj'
# Tile sizes that reproduce the lab's own cmu wall and concrete floor mapping, in metres.
_CMU_TILE = 1.6
_CMU_V_PER_M = 0.25 / 3.0
_FLOOR_TILE = (0.8410, 0.6663)
# World point at the lab floor's texture origin (u = 0) and its top edge (v = 1).
_FLOOR_ORIGIN = (-3.4, 1.974)
_TRIM_MESH = 'meshes/mill_static__c_1f1f1fff.obj'


def corridor_rectangles():
    """Return the free floor of each hallway leg as (x0, y0, x1, y1)."""
    half = WIDTH / 2
    rectangles = []
    for index, (a, b) in enumerate(zip(CENTERLINE, CENTERLINE[1:])):
        x0, x1 = sorted((a[0], b[0]))
        y0, y1 = sorted((a[1], b[1]))
        rectangles.append((x0 - half, y0 - half, x1 + half,
                           OUTER_Y if index == 0 else y1 + half))
    return rectangles


def exit_rectangle():
    """Return the gap in the far end wall, the same width as the lab door."""
    x, y = CENTERLINE[-1]
    half = (DOOR_X[1] - DOOR_X[0]) / 2
    end = y - WIDTH / 2
    return (x - half, end - THICKNESS, x + half, end)


def wall_rectangles():
    """Outline the union of the legs, leaving the lab end and the exit open."""
    free = corridor_rectangles()
    grown = [(x0 - THICKNESS, y0 - THICKNESS, x1 + THICKNESS, min(y1 + THICKNESS, OUTER_Y))
             for x0, y0, x1, y1 in free]
    free.append(exit_rectangle())
    xs = sorted({round(v, 4) for r in free + grown for v in (r[0], r[2])})
    ys = sorted({round(v, 4) for r in free + grown for v in (r[1], r[3])})

    def inside(x, y, rectangles):
        return any(x0 < x < x1 and y0 < y < y1 for x0, y0, x1, y1 in rectangles)

    walls = []
    for (y0, y1), (x0, x1) in product(zip(ys, ys[1:]), zip(xs, xs[1:])):
        x, y = (x0 + x1) / 2, (y0 + y1) / 2
        if inside(x, y, grown) and not inside(x, y, free):
            if walls and walls[-1][1] == y0 and walls[-1][2] == x0:
                walls[-1] = (walls[-1][0], y0, x1, y1)
            else:
                walls.append((x0, y0, x1, y1))
    return walls


def box(link, kind, low, high, name=None):
    """Append an axis-aligned URDF box between two opposite corners."""
    item = ET.SubElement(link, kind, name=name or 'hallway')
    center = (np.array(low) + high) / 2
    ET.SubElement(item, 'origin', xyz=' '.join(map(str, center.round(5))), rpy='0 0 0')
    size = ' '.join(map(str, np.subtract(high, low).round(5)))
    ET.SubElement(ET.SubElement(item, 'geometry'), 'box', size=size)


def local_material(assets, output, material):
    """
    Copy a lab material next to the generated meshes, with textures beside it.

    The OBJ loader resolves a material's textures against the mesh's own folder, so the
    lab's ../textures path would not be found from the launch directory.
    """
    target = output / f'{material}.mtl'
    if target.exists():
        return
    if not (output / 'textures').exists():
        (output / 'textures').symlink_to((assets / 'textures').resolve(), True)
    text = (assets / 'meshes' / f'{material}.mtl').read_text()
    text = re.sub(r'(map_\w+\s+)\S*?([^/\s]+)\s*$',
                  lambda m: m.group(1) + 'textures/' + m.group(2), text, flags=re.M)
    target.write_text(text)


def cmu_uv(point, normal):
    """Map a wall point to the lab's cmu strip, continuing across adjoining walls."""
    along = point[0] if abs(normal[1]) > .5 or abs(normal[2]) > .5 else point[1]
    return along / _CMU_TILE, .75 + point[2] * _CMU_V_PER_M


def floor_uv(point, normal):
    """Map a floor point to the lab's concrete tiling in world coordinates."""
    return ((point[0] - _FLOOR_ORIGIN[0]) / _FLOOR_TILE[0],
            1 + (point[1] - _FLOOR_ORIGIN[1]) / _FLOOR_TILE[1])


def textured_box(link, assets, output, kind, low, high, material, uv, name=None,
                 center=None, yaw=0.0):
    """
    Add a visual box whose UVs follow the lab's material scale, not one stretch per face.

    Without a centre, low and high are world corners. With one, they are corners in the box's
    own frame, which is turned by yaw about the centre.
    """
    low, high = np.array(low, float), np.array(high, float)
    origin = (low + high) / 2 if center is None else np.array(center, float)
    shift = origin if center is None else 0.0
    local_material(assets, output, material)
    lines = [f'mtllib {material}.mtl', f'usemtl {material}']
    index = 1
    for axis in range(3):
        for sign in (-1, 1):
            normal = np.zeros(3)
            normal[axis] = sign
            lines.append('vn ' + ' '.join(map(str, normal)))
    for axis in range(3):
        for sign in (-1, 1):
            normal = np.zeros(3)
            normal[axis] = sign
            u, v = [(axis + 1) % 3, (axis + 2) % 3]
            corners = []
            for a, b in ((0, 0), (1, 0), (1, 1), (0, 1)):
                point = np.where(np.arange(3) == axis, high if sign > 0 else low, low)
                point[u] = (low, high)[a][u]
                point[v] = (low, high)[b][v]
                corners.append(point)
            if sign < 0:
                corners.reverse()
            for point in corners:
                lines.append('v ' + ' '.join(f'{c:.5f}' for c in point - shift))
                lines.append('vt %.5f %.5f' % uv(point, normal))
            face = axis * 2 + (sign > 0) + 1
            lines.append('f ' + ' '.join(f'{index + i}/{index + i}/{face}' for i in range(4)))
            index += 4
    path = output / f'{material}_{len(list(output.glob(material + "_*.obj")))}.obj'
    path.write_text('\n'.join(lines) + '\n')
    item = ET.SubElement(link, kind, name=name or material)
    ET.SubElement(item, 'origin', xyz=' '.join(map(str, origin.round(5))), rpy=f'0 0 {yaw:.6f}')
    ET.SubElement(ET.SubElement(item, 'geometry'), 'mesh', filename=str(path))


def oriented_box(link, kind, center, size, yaw, name):
    """Append a URDF box centred at a point and turned about the vertical axis."""
    item = ET.SubElement(link, kind, name=name)
    ET.SubElement(item, 'origin', xyz=' '.join(map(str, np.round(center, 5))),
                  rpy=f'0 0 {yaw:.6f}')
    ET.SubElement(ET.SubElement(item, 'geometry'), 'box',
                  size=' '.join(map(str, np.round(size, 5))))


def _trim_without_doorway(assets, output):
    """Copy the dark trim mesh without the baseboard faces that cross the opening."""
    source = assets / _TRIM_MESH
    vertices, kept, removed = [], [], 0
    for line in source.read_text().splitlines():
        if line.startswith('v '):
            vertices.append([float(v) for v in line.split()[1:4]])
        elif line.startswith('f '):
            face = np.array([vertices[int(token.split('/')[0]) - 1] for token in line.split()[1:]])
            if (face[:, 1].max() < INNER_Y + .01 and face[:, 2].max() < .11
                    and face[:, 0].min() < DOOR_X[1] and face[:, 0].max() > DOOR_X[0]):
                removed += 1
                continue
        elif line.startswith('mtllib '):
            local_material(assets, output, line.split(None, 1)[1].removesuffix('.mtl'))
            line = 'mtllib ' + line.split(None, 1)[1]
        kept.append(line)
    path = output / 'trim_open.obj'
    path.write_text('\n'.join(kept) + '\n')
    return path, removed


def door_template(robot):
    """
    Return the lab door's visuals as (mesh, position) so a layout can reuse them.

    A position of None means the mesh is already placed in lab coordinates.
    """
    parts = []
    for item in robot.find("link[@name='mill_static']").findall('visual'):
        mesh = item.find('geometry/mesh')
        if mesh is not None and mesh.get('filename') in _DOOR_PARTS:
            xyz = np.array([float(v) for v in item.find('origin').get('xyz').split()])
            parts.append((mesh.get('filename'), xyz if xyz.any() else None))
    if len(parts) != 3:
        raise ValueError('Lab door visuals do not match the pinned assets')
    return parts


def add_hallway(robot, assets, output, corridor=True):
    """
    Open the lab door in memory. The imported files stay untouched.

    With corridor=False only the door and the lab's south wall are rebuilt, for a layout
    that supplies everything outside the lab.
    """
    link = robot.find("link[@name='mill_static']")
    removed = {'door': 0, 'wall': 0, 'baseboard': 0}
    for item in list(link):
        if item.tag not in ('visual', 'collision'):
            continue
        shape = item.find('geometry')[0]
        filename = shape.get('filename')
        size = [float(v) for v in shape.get('size', '0 0 0').split()]
        origin = item.find('origin')
        xyz = [float(v) for v in (origin.get('xyz') if origin is not None else '0 0 0').split()]
        in_doorway = DOOR_X[0] <= xyz[0] <= DOOR_X[1] and -2.05 < xyz[1] < -1.95
        if filename in _DOOR_PARTS or (item.tag == 'collision' and in_doorway):
            removed['door'] += 1
        elif xyz[1] < INNER_Y and (filename == _WALL_MESH or size[1:] == [.2, 3.0]):
            removed['wall'] += 1
        elif item.tag == 'collision' and size[1:] == [.008, .1] and xyz[1] < -2.0:
            removed['baseboard'] += 1
        else:
            if filename == _TRIM_MESH:
                path, faces = _trim_without_doorway(assets, output)
                if not faces:
                    raise ValueError('No baseboard found in the lab trim mesh')
                shape.set('filename', str(path))
            continue
        link.remove(item)
    # Three door visuals and three collisions; fail loudly if the assets change.
    if removed != {'door': 6, 'wall': 2, 'baseboard': 1}:
        raise ValueError(f'Lab door parts do not match the pinned assets: {removed}')

    west, east = -3.4, 1.65
    for x0, x1 in ((west, DOOR_X[0]), (DOOR_X[1], east)):
        box(link, 'collision', (x0, OUTER_Y, 0), (x1, INNER_Y, 3.0))
        textured_box(link, assets, output, 'visual', (x0, OUTER_Y, 0), (x1, INNER_Y, 3.0),
                     'cmu', cmu_uv)
        box(link, 'collision', (x0, INNER_Y - .004, 0), (x1, INNER_Y + .004, .1))
        box(link, 'visual', (x0, INNER_Y - .004, 0), (x1, INNER_Y + .004, .1))
    if not corridor:
        return
    for x0, y0, x1, y1 in wall_rectangles():
        box(link, 'collision', (x0, y0, 0), (x1, y1, WALL_HEIGHT), WALL)
        textured_box(link, assets, output, 'visual', (x0, y0, 0), (x1, y1, WALL_HEIGHT),
                     'cmu', cmu_uv)
    lowest = min(r[1] for r in wall_rectangles())
    # Floor south of the lab and down both sides of it, so the outside is drivable.
    left, right = -3.5 - MARGIN, 1.75 + MARGIN
    for x0, y0, x1, y1 in (
            (left, lowest - MARGIN, right, INNER_Y),
            (left, INNER_Y, west, 2.2), (east, INNER_Y, right, 2.2)):
        box(link, 'collision', (x0, y0, -.01), (x1, y1, 0), FLOOR)
        textured_box(link, assets, output, 'visual', (x0, y0, -.01), (x1, y1, 0),
                     'floor', floor_uv)
