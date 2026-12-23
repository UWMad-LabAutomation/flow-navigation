# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Build a static Gazebo lab and its aligned Nav2 occupancy grid from the same URDF."""

from collections import defaultdict
import itertools
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from robot_simulation.furnishing import furnishing_model
from robot_simulation.hallway import add_hallway, door_template, FLOOR, WALL
from robot_simulation.layout import (
    add_layout, CEILING, furnishings, GLASS, load_layout, PANEL, PILLAR, TRIM,
)
from robot_simulation.person import (
    check_person, check_route, check_walker_spawn, person_model, room_keepout,
)
from robot_simulation.person_walker import build_route, Route
from robot_simulation.props import carton_model, COLOURS, FUEL, fuel_model, WATER
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation


RESOLUTION = 0.05
HEIGHT = 2.0
BANDS = ((1, 0., .35), (2, .35, .88), (4, .88, HEIGHT))
URDF = 'stanat_ta315_2hi.urdf'
CEILING_MESHES = {'meshes/ceiling.obj', 'meshes/mill_static__c_fffff7ff.obj'}
CORNERS = np.array(list(itertools.product((-1, 1), repeat=3)))


def vector(text):
    """Read a URDF vector in metres or radians."""
    return np.fromstring(text, sep=' ')


def transform(element):
    """Return the parent-to-child transform at the exported zero joint position."""
    matrix = np.eye(4)
    origin = element.find('origin')
    if origin is not None:
        matrix[:3, 3] = vector(origin.get('xyz', '0 0 0'))
        matrix[:3, :3] = Rotation.from_euler('xyz', vector(origin.get('rpy', '0 0 0'))).as_matrix()
    return matrix


def link_transforms(robot):
    """Compose every fixed and moving link in the lab's world frame."""
    poses = {'world': np.eye(4)}
    pending = list(robot.findall('joint'))
    while pending:
        before = len(pending)
        for joint in pending[:]:
            parent = joint.find('parent').get('link')
            if parent in poses:
                poses[joint.find('child').get('link')] = poses[parent] @ transform(joint)
                pending.remove(joint)
        if len(pending) == before:
            raise ValueError('Disconnected lab joint tree')
    return poses


def collision_vertices(shape, assets):
    """Bound each primitive or convex STL for conservative cell intersection tests."""
    if shape.tag == 'box':
        return CORNERS * vector(shape.get('size')) / 2
    if shape.tag == 'mesh':
        triangles = np.fromfile(assets / shape.get('filename'),
                                dtype='(3,)<f4,(3,3)<f4,<u2', offset=84)
        return triangles['f1'].reshape(-1, 3) * vector(shape.get('scale', '1 1 1'))
    radius = float(shape.get('radius'))
    if shape.tag == 'sphere':
        return CORNERS * radius
    if shape.tag != 'cylinder':
        raise ValueError(f'Unsupported lab collision {shape.tag}')
    # A circumscribed polygon contains the round section, including between vertices.
    angles = np.arange(24) * (math.pi / 12)
    ring = np.column_stack((np.cos(angles), np.sin(angles))) * radius / math.cos(math.pi / 24)
    half = float(shape.get('length')) / 2
    return np.vstack([np.column_stack((ring, np.full(24, z))) for z in (-half, half)])


def _floor_gaps(slabs):
    """Split the space outside the union of the floor rectangles into forbidden boxes."""
    rectangles = [(v[:, :2].min(0), v[:, :2].max(0)) for v in slabs]
    xs = sorted({round(p[0], 8) for pair in rectangles for p in pair})
    bottom = min(a[1] for a, _ in rectangles)
    top = max(b[1] for _, b in rectangles)
    for x0, x1 in zip(xs, xs[1:]):
        # Sweep the covered Y intervals in a strip between consecutive floor edges.
        x = (x0 + x1) / 2
        covered = sorted((a[1], b[1]) for a, b in rectangles if a[0] < x < b[0])
        y = bottom
        for y0, y1 in [*covered, (top, top)]:
            if y0 > y + 1e-8:
                yield np.array([x0, y, 0.]), np.array([x1, y0, HEIGHT])
            y = max(y, y1)


def occupancy(solids, floor):
    """Project the travel-height solids onto a 5 cm grid, including sub-cell features."""
    lower = np.floor(floor[:, :2].min(0) / RESOLUTION).astype(int) - 6
    upper = np.ceil(floor[:, :2].max(0) / RESOLUTION).astype(int) + 6
    grid = np.full(tuple((upper - lower)[::-1]), 0, dtype=np.uint8)
    y, x = np.indices(grid.shape)
    centers = (np.stack((x, y), axis=2) + lower + 0.5) * RESOLUTION
    inside = (centers >= floor[:, :2].min(0)) & (centers <= floor[:, :2].max(0))
    grid[inside.all(axis=2)] = 254
    for points in solids:
        if points[:, 2].max() <= 1e-6 or points[:, 2].min() > HEIGHT:
            continue
        xy = points[:, :2]
        # Separating axes for a convex hull vs. square cells. The bounding box
        # supplies the two cell axes. Hull normals supply the remaining axes.
        start = np.maximum(np.floor(xy.min(0) / RESOLUTION).astype(int) - lower, 0)
        stop = np.minimum(np.ceil(xy.max(0) / RESOLUTION).astype(int) - lower, upper - lower)
        if np.any(stop <= start):
            continue
        region = np.s_[start[1]:stop[1], start[0]:stop[0]]
        equations = ConvexHull(xy).equations
        normals = equations[:, :2]
        extent = np.abs(normals).sum(axis=1) * (RESOLUTION / 2)
        overlaps = (centers[region] @ normals.T + equations[:, 2]) <= extent + 1e-10
        grid[region][overlaps.all(axis=2)] = 0
    return grid, lower * RESOLUTION


def add_geometry(link, source, pose, assets, name):
    """Copy a URDF visual or collision with its world pose into a static SDF link."""
    item = ET.SubElement(link, source.tag, name=name)
    quat = Rotation.from_matrix(pose[:3, :3]).as_quat()
    ET.SubElement(item, 'pose', rotation_format='quat_xyzw').text = ' '.join(
        map(str, [*pose[:3, 3], *quat]))
    shape = source.find('geometry')[0]
    target = ET.SubElement(ET.SubElement(item, 'geometry'), shape.tag)
    for key, value in shape.attrib.items():
        if key == 'filename':
            path = assets / value
            if not path.is_file():
                raise FileNotFoundError(path)
            ET.SubElement(target, 'uri').text = path.as_uri()
        else:
            ET.SubElement(target, key).text = value
    if source.tag != 'visual':
        return
    name = source.get('name')
    if shape.get('filename') in CEILING_MESHES or name in (CEILING, PANEL, GLASS, TRIM):
        # A ceiling would shadow the whole room from the overhead sun.
        ET.SubElement(item, 'cast_shadows').text = 'false'
    if name == GLASS:
        ET.SubElement(item, 'transparency').text = '0.45'
        material = ET.SubElement(item, 'material')
        ET.SubElement(material, 'ambient').text = '0.35 0.55 0.75 1'
        ET.SubElement(material, 'diffuse').text = '0.35 0.55 0.75 1'
        ET.SubElement(material, 'specular').text = '1 1 1 1'
    elif name == TRIM:
        material = ET.SubElement(item, 'material')
        for key in ('ambient', 'diffuse'):
            ET.SubElement(material, key).text = '0.03 0.03 0.03 1'
    elif name == PILLAR:
        material = ET.SubElement(item, 'material')
        for key in ('ambient', 'diffuse'):
            ET.SubElement(material, key).text = '0.62 0.6 0.52 1'
    elif name in COLOURS:
        if name == WATER:
            ET.SubElement(item, 'transparency').text = '0.45'
        material = ET.SubElement(item, 'material')
        for key in ('ambient', 'diffuse'):
            ET.SubElement(material, key).text = '%.2f %.2f %.2f 1' % COLOURS[name]
    elif name == PANEL:
        material = ET.SubElement(item, 'material')
        for key, value in (('ambient', '0.9 0.9 0.85 1'), ('diffuse', '0.9 0.9 0.85 1'),
                           ('emissive', '1 1 0.92 1')):
            ET.SubElement(material, key).text = value


def _group_hardware(room, parts, grid, origin, layers):
    """Enclose nearby small fittings only where every covered map cell is occupied."""
    groups = defaultdict(list)
    grouped = []
    for link, collision, xyz in parts:
        low, high = xyz.min(0), xyz.max(0)
        if (high - low).max() < 0.15 and low[2] >= 0:
            bucket = tuple(np.floor((low + high) / (2 * 0.15)))
            groups[link, bucket].append((collision, low, high))

    for index, group in enumerate(groups.values()):
        if len(group) < 2:
            continue
        items, lows, highs = zip(*group)
        low = np.min(lows, axis=0)
        high = np.max(highs, axis=0)
        i, j = np.floor((low[:2] - origin) / RESOLUTION).astype(int)
        u, v = np.ceil((high[:2] - origin) / RESOLUTION).astype(int)
        if i < 0 or j < 0 or u > grid.shape[1] or v > grid.shape[0] or grid[j:v, i:u].any():
            continue
        # Include the entire grouped collision box in the corresponding height masks.
        for bit, bottom, top in BANDS:
            if high[2] >= bottom and low[2] <= top:
                layers[j:v, i:u] |= bit
        for item in items:
            room.remove(item)
        box = ET.SubElement(room, 'collision', name=f'hardware_group_{index}')
        ET.SubElement(box, 'pose').text = ' '.join(map(str, (low + high) / 2)) + ' 0 0 0'
        grouped.append((box.get('name'), low, high, 0.))
        shape = ET.SubElement(ET.SubElement(box, 'geometry'), 'box')
        ET.SubElement(shape, 'size').text = ' '.join(map(str, high - low))
    return grouped


def generate_lab(worlds, output, spawn, show_ceiling=False, full_collisions=False,
                 hallway=False, shadows=True, people=(), layout=None, walkers=(), furnish=True,
                 roof=True, map_band=None):
    """Generate a private per-launch world and map without changing imported assets."""
    worlds = Path(worlds).resolve()
    assets = worlds / 'lab_twin'
    if not (assets / URDF).is_file():
        raise FileNotFoundError(
            'Run python3 src/robot_simulation/scripts/import_lab_scene.py from robot_ws '
            'and rebuild robot_simulation to install the lab assets.')
    robot = ET.parse(assets / URDF)
    transforms = link_transforms(robot)
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    if layout:
        # The layout supplies everything outside the lab, in place of the fixed hallway.
        door = door_template(robot.getroot())
        add_hallway(robot.getroot(), assets, output, corridor=False)
        spec = load_layout(worlds, layout)
        cartons, models = add_layout(robot.getroot().find("link[@name='mill_static']"), assets,
                                     output, spec, show_ceiling, door,
                                     worlds / 'props' / 'hall_tile' / 'hall_tile.png',
                                     worlds / 'props' if furnish else None, roof)
    elif hallway:
        add_hallway(robot.getroot(), assets, output)
    ET.register_namespace('gz', 'http://gazebosim.org/schema')
    tree = ET.parse(worlds / 'flow_base.sdf')
    world = tree.find('world')
    world.set('name', 'rolling_mill_lab')
    # 200 Hz still divides the 100 Hz IMU, 50 Hz EKF and 20 Hz drive periods.
    # Avoid publishing clock and joint state at 1 kHz for the entire lab.
    physics = world.find('physics')
    physics.set('name', '5ms')
    physics.find('max_step_size').text = '0.005'
    # The sdf default draws Gazebo's ground grid through every floor.
    ET.SubElement(world.find('scene'), 'grid').text = 'false'
    if shadows:
        # Slightly off-vertical sun so objects throw readable shadows. Lower ambient
        # light keeps them visible. Sensors use physics rays, so this is only for looks.
        world.find('scene/ambient').text = '0.45 0.45 0.45 1'
        world.find('scene/shadows').text = 'true'
        sun = world.find("light[@name='sun']")
        sun.find('cast_shadows').text = 'true'
        sun.find('direction').text = '0.3 0.2 -1'
        sun.find('diffuse').text = '0.9 0.9 0.9 1'
    # A directional light's position does nothing, but the GUI draws a marker there. Keep
    # that marker far above the lab instead of among the walls.
    world.find("light[@name='sun']/pose").text = '0 0 500 0 0 0'
    # The imported floor slab replaces the template plane. Preserve wheel friction.
    ground = world.find("model[@name='ground_plane']")
    surface = ground.find('link/collision/surface')
    world.remove(ground)
    model = ET.SubElement(world, 'model', name='rolling_mill_lab_static')
    ET.SubElement(model, 'static').text = 'true'
    room = ET.SubElement(model, 'link', name='room')
    floor = None
    parts = []
    extension = []
    oriented = {}
    for link in robot.findall('link'):
        frame = transforms[link.get('name')]
        for kind in ('visual', 'collision'):
            for i, source in enumerate(link.findall(kind)):
                shape = source.find('geometry')[0]
                if (not show_ceiling and kind == 'visual'
                        and shape.get('filename') in CEILING_MESHES):
                    continue
                pose = frame @ transform(source)
                name = f"{link.get('name')}_{kind}_{i}"
                if layout and kind == 'collision' and source.get('name') == FLOOR:
                    # Keep the plan rectangles for navigation. Physics gets a single slab.
                    extension.append(collision_vertices(shape, assets) @ pose[:3, :3].T
                                     + pose[:3, 3])
                    continue
                add_geometry(room, source, pose, assets, name)
                if kind == 'collision':
                    vertices = collision_vertices(shape, assets) @ pose[:3, :3].T + pose[:3, 3]
                    if name == 'mill_static_collision_0':
                        if abs(vertices[:, 2].max()) > 1e-6:
                            raise ValueError('Expected lab floor at z=0')
                        floor = vertices
                        floor_collision = room[-1]
                        room[-1].append(surface)
                    elif source.get('name') == FLOOR:
                        room[-1].append(surface)
                        extension.append(vertices)
                    else:
                        parts.append((link.get('name'), room[-1], vertices))
                        if (source.get('name') == WALL and shape.tag == 'box'
                                and abs(pose[0, 0] * pose[0, 1]) > 1e-5):
                            # Generated wall boxes rotate only about Z. Preserve their local
                            # dimensions and world centre for the exact height checks.
                            center, half = pose[:3, 3], vector(shape.get('size')) / 2
                            oriented[name] = (center - half, center + half,
                                              math.atan2(pose[1, 0], pose[0, 0]))
    if floor is None:
        raise ValueError('Missing lab floor')
    floor_room = floor
    floor = np.vstack([floor, *extension])
    low, high = floor.min(0), floor.max(0)
    solids = [xyz for _, _, xyz in parts]
    bounds = []
    if layout:
        # Continuous wheel contact across thresholds, with the original friction and z=0.
        # Keep the separate textured floor visuals and exclude exterior voids from Nav2.
        floor_collision.find('pose').text = ' '.join(map(str, (low + high) / 2)) + ' 0 0 0 1'
        floor_collision.find('geometry/box/size').text = ' '.join(map(str, high - low))
        for lo, hi in _floor_gaps([floor_room, *extension]):
            bounds.append(('outside_floor', lo, hi, 0.))
            solids.append(np.where(CORNERS > 0, hi, lo))
    grid, origin = occupancy(solids, floor)
    # Retain all collision heights for the independent swept-body checks.
    layers = np.zeros_like(grid)
    for bit, bottom, top in BANDS:
        band, _ = occupancy((v for v in solids
                             if v[:, 2].max() >= bottom and v[:, 2].min() <= top), floor)
        layers[band == 0] |= bit
    if not full_collisions:
        bounds.extend(_group_hardware(room, parts, grid, origin, layers))
    # Match the exported SDF, including any consolidated hardware boxes.
    retained = set(room.findall('collision'))
    for _, item, v in parts:
        if item in retained:
            name = item.get('name')
            bounds.append((name, *oriented.get(name, (v.min(0), v.max(0), 0.))))
    # Preserve the floor perimeter independently of the rasterized wall cells.
    for axis in (0, 1):
        for side in (low[axis], high[axis]):
            lo, hi = low.copy(), high.copy()
            lo[axis], hi[axis], hi[2] = side - .0001, side + .0001, HEIGHT
            bounds.append(('floor_edge', lo, hi, 0.))
    keepout = room_keepout(floor_room)
    for i, pose in enumerate(people):
        check_person(pose, keepout, grid, origin, RESOLUTION, spawn)
        world.append(person_model(f'person_{i}', pose))
    if layout and cartons:
        mesh = worlds / 'props' / 'cardboard_box/meshes/cardboard_box.dae'
        if not mesh.is_file():
            raise FileNotFoundError(mesh)
        world.append(carton_model(cartons, mesh))
    if layout and models:
        for name in {m[0] for m in models}:
            if not (worlds / 'props' / FUEL[name][0]).is_file():
                raise FileNotFoundError(worlds / 'props' / FUEL[name][0])
        world.append(fuel_model(models, worlds / 'props'))
    # Furniture in the open rooms always has collisions, so always draw it.
    placed = furnishings(spec, solid_only=not furnish) if layout else []
    if placed:
        world.append(furnishing_model([(*item['world'][:2], item['world'][2], item['parts'])
                                       for item in placed]))
    for i, walker in enumerate(walkers, len(people)):
        route = Route(build_route(walker['points']))
        check_route(route.loop, keepout, grid, origin, RESOLUTION)
        check_walker_spawn(route.loop, spawn)
        route.save(output / f'person_route_{i}.json')
        x, y, yaw = route.pose_at(walker['start'])
        world.append(person_model(f'person_{i}', (x, y, yaw), {
            'route_file': output / f'person_route_{i}.json', 'speed': walker['speed'],
            'start': walker['start']}))
    (output / 'person_keepout.txt').write_text(' '.join(map(str, keepout)) + '\n')
    x, y, yaw = spawn
    base = world.find("model[@name='flow_base']")
    z = base.findtext('pose').split()[2]
    base.find('pose').text = f'{x} {y} {z} 0 0 {yaw}'
    np.save(output / 'bands.npy', layers)
    with (output / 'lab_bounds.txt').open('w') as stream:
        for name, lo, hi, yaw in bounds:
            if hi[2] > 0 and lo[2] <= HEIGHT:
                print(name, *lo, *hi, yaw, file=stream)
    tree.write(output / 'lab.sdf', encoding='utf-8', xml_declaration=True)
    if map_band is not None:
        # The registered 2D map can approximate the supplied ESDF slice. Never
        # restrict the physical world, route checks or rail bounds to this band.
        bottom, top = map_band
        grid, _ = occupancy((v for v in solids
                             if v[:, 2].max() >= bottom and v[:, 2].min() <= top), floor)
    header = f'P5\n{grid.shape[1]} {grid.shape[0]}\n255\n'.encode()
    (output / 'lab.pgm').write_bytes(header + grid[::-1].tobytes())
    (output / 'lab.yaml').write_text(
        f'image: lab.pgm\nmode: trinary\nresolution: {RESOLUTION}\n'
        f'origin: [{origin[0]:.3f}, {origin[1]:.3f}, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return grid, origin


def check_spawn(grid, origin, spawn, footprint, padding):
    """Reject a padded rectangular footprint intersecting any occupied map cell."""
    x, y, yaw = spawn
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array([[c, -s], [s, c]])
    corners = np.array(footprint)
    corners += np.sign(corners) * padding
    world = corners @ rotation.T + [x, y]
    if ((world < origin).any() or
            (world >= origin + np.array(grid.shape[::-1]) * RESOLUTION).any()):
        raise ValueError('Lab spawn lies outside the map')
    cells = (np.argwhere(grid == 0)[:, ::-1] + 0.5) * RESOLUTION + origin
    axes = np.vstack([np.eye(2), rotation.T])
    half = np.abs(axes).sum(axis=1) * RESOLUTION / 2
    shape = world @ axes.T
    centers = cells @ axes.T
    overlap = (centers + half > shape.min(0) + 1e-9) & (centers - half < shape.max(0) - 1e-9)
    if overlap.all(axis=1).any():
        raise ValueError(f'Padded footprint at {spawn} overlaps the lab map. '
                         'Choose a clear spawn_x, spawn_y and spawn_yaw.')
