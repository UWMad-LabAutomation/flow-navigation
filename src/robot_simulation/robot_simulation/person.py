# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Build a human-sized kinematic collision body and keep it out of the rolling-mill room."""

import math
import xml.etree.ElementTree as ET

import numpy as np

# Each part is (name, shape, size, centre z, centre y, visual shape, colour). Collisions use
# only box, sphere and cylinder, the shapes the batched CPU camera can cast against.
HEIGHT = 1.71
RADIUS = 0.25
MASS = 70.0
PARTS = (
    ('leg_left', 'cylinder', (0.075, 0.86), 0.43, 0.10, 'capsule', 'pants'),
    ('leg_right', 'cylinder', (0.075, 0.86), 0.43, -0.10, 'capsule', 'pants'),
    ('torso', 'box', (0.24, 0.38, 0.58), 1.15, 0.0, 'box', 'shirt'),
    ('arm_left', 'cylinder', (0.045, 0.62), 1.12, 0.235, 'capsule', 'shirt'),
    ('arm_right', 'cylinder', (0.045, 0.62), 1.12, -0.235, 'capsule', 'shirt'),
    ('head', 'sphere', (0.105,), 1.60, 0.0, 'sphere', 'skin'),
)
COLOURS = {'pants': '0.12 0.16 0.30 1', 'shirt': '0.78 0.35 0.12 1', 'skin': '0.85 0.65 0.52 1'}
WALL_THICKNESS = 0.2


def parse_people(text):
    """Read 'x,y,yaw;x,y,yaw' into poses. Empty text means nobody."""
    people = []
    for item in filter(None, (part.strip() for part in text.split(';'))):
        values = [float(v) for v in item.split(',')]
        if len(values) != 3 or not all(map(math.isfinite, values)):
            raise ValueError(f'A person needs finite x,y,yaw, got {item!r}')
        people.append(tuple(values))
    return people


def room_keepout(floor):
    """Return the imported room's footprint (x0, y0, x1, y1), walls included."""
    low, high = floor[:, :2].min(0) - WALL_THICKNESS, floor[:, :2].max(0) + WALL_THICKNESS
    return (*low, *high)


def in_keepout(x, y, keepout, radius=RADIUS):
    """Return whether a person's circle touches the keep-out rectangle."""
    x0, y0, x1, y1 = keepout
    nearest = np.array([min(max(x, x0), x1), min(max(y, y0), y1)])
    return np.hypot(*(nearest - [x, y])) < radius


def check_person(pose, keepout, grid, origin, resolution, robot=None):
    """Reject a person inside the room, in a wall, off the map or on top of the robot."""
    x, y, _ = pose
    if in_keepout(x, y, keepout):
        raise ValueError(f'Person at {pose} is in the rolling-mill room, which is off limits')
    cells = (np.argwhere(grid == 0)[:, ::-1] + 0.5) * resolution + origin
    extent = np.array(grid.shape[::-1]) * resolution
    centre = np.array([x, y])
    if (centre - RADIUS < origin).any() or (centre + RADIUS > origin + extent).any():
        raise ValueError(f'Person at {pose} lies outside the map')
    if (np.hypot(*(cells - [x, y]).T) < RADIUS + resolution * math.sqrt(.5)).any():
        raise ValueError(f'Person at {pose} overlaps an occupied map cell')
    if robot is not None and math.hypot(x - robot[0], y - robot[1]) < 1.0:
        raise ValueError(f'Person at {pose} is within 1 m of the robot spawn')


def _shape(parent, kind, size):
    """Append a geometry element. Capsules take (radius, cylinder length)."""
    geometry = ET.SubElement(parent, 'geometry')
    shape = ET.SubElement(geometry, kind)
    if kind == 'box':
        ET.SubElement(shape, 'size').text = ' '.join(map(str, size))
    else:
        ET.SubElement(shape, 'radius').text = str(size[0])
        if kind in ('cylinder', 'capsule'):
            ET.SubElement(shape, 'length').text = str(size[1])


def person_model(name, pose):
    """Return a kinematic SDF model that a later system can move along any path."""
    x, y, yaw = pose
    model = ET.Element('model', name=name)
    ET.SubElement(model, 'pose').text = f'{x} {y} 0 0 0 {yaw}'
    link = ET.SubElement(model, 'link', name='body')
    ET.SubElement(link, 'gravity').text = 'false'
    ET.SubElement(link, 'kinematic').text = 'true'
    inertial = ET.SubElement(link, 'inertial')
    ET.SubElement(inertial, 'pose').text = '0 0 0.85 0 0 0'
    ET.SubElement(inertial, 'mass').text = str(MASS)
    # Upright box of 0.4 x 0.3 x 1.7 m for the provisional inertia.
    inertia = ET.SubElement(inertial, 'inertia')
    for key, value in zip(('ixx', 'iyy', 'izz'), (
            MASS / 12 * (0.3**2 + HEIGHT**2), MASS / 12 * (0.4**2 + HEIGHT**2),
            MASS / 12 * (0.4**2 + 0.3**2))):
        ET.SubElement(inertia, key).text = f'{value:.4f}'
    for part, kind, size, z, side, visual, colour in PARTS:
        pose_text = f'0 {side} {z} 0 0 0'
        collision = ET.SubElement(link, 'collision', name=f'{part}_collision')
        ET.SubElement(collision, 'pose').text = pose_text
        _shape(collision, kind, size)
        item = ET.SubElement(link, 'visual', name=f'{part}_visual')
        ET.SubElement(item, 'pose').text = pose_text
        # A capsule's length excludes its end caps, so shorten it to the same overall height.
        shown = (size[0], size[1] - 2 * size[0]) if visual == 'capsule' else size
        _shape(item, visual, shown)
        material = ET.SubElement(item, 'material')
        for key in ('ambient', 'diffuse'):
            ET.SubElement(material, key).text = COLOURS[colour]
    return model
