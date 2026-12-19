# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Check room projection, frame composition, spawn placement and collision grouping."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from robot_simulation.lab_scene import (
    check_spawn, collision_vertices, generate_lab, link_transforms, occupancy, RESOLUTION,
    URDF, vector,
)
from scipy.spatial.transform import Rotation
import yaml


WORLDS = Path(__file__).resolve().parents[1] / 'worlds'
FOOTPRINT = [[.34, .38], [.34, -.38], [-.28, -.38], [-.28, .38]]
SPAWN = (-.75, -.85, math.pi / 2)


def test_chained_zero_pose():
    """Apply parent rotations to nested translations independent of joint order."""
    robot = ET.fromstring("""
      <robot>
        <joint><parent link="base"/><child link="part"/><origin xyz="2 0 0"/></joint>
        <joint><parent link="world"/><child link="base"/>
          <origin xyz="1 0 0" rpy="0 0 1.5707963267948966"/></joint>
      </robot>""")
    assert link_transforms(robot)['part'][:3, 3] == pytest.approx([1, 2, 0])


def test_thin_obstacles_and_height_limits():
    """Keep narrow features and ignore the ground and overhead fittings."""
    shape = ET.fromstring('<box size="0.008 0.020 0.04"/>')
    item = collision_vertices(shape, None)
    floor = collision_vertices(ET.fromstring('<box size="2 2 0.02"/>'), None) - [0, 0, .01]
    grid, origin = occupancy([floor, item + [.02, .02, .7], item + [.4, .2, 2.8]], floor)
    x, y = np.floor(-origin / RESOLUTION).astype(int)
    assert grid[y, x] == 0
    assert grid[y + 4, x + 8] == 254
    assert grid[0, 0] == 0


def test_start_check_uses_padded_heading():
    """Rotating the base changes the sweep, and padding covers the last two cm."""
    grid = np.full((50, 50), 254, dtype=np.uint8)
    origin = np.array([-1.25, -1.25])
    grid[32, 25] = 0
    check_spawn(grid, origin, (0, 0, math.pi / 2), FOOTPRINT, 0)
    for yaw in (0, math.pi / 2):
        with pytest.raises(ValueError, match='overlaps'):
            check_spawn(grid, origin, (0, 0, yaw), FOOTPRINT, .02)


def projected_room(room):
    """Independently project the actual exported SDF, including grouped fittings."""
    solids = []
    for collision in room.findall('collision'):
        shape = collision.find('geometry')[0]
        if shape.tag == 'mesh':
            shape.set('filename', shape.findtext('uri').removeprefix('file://'))
        for key in ('length', 'size', 'scale', 'radius'):
            if shape.find(key) is not None:
                shape.set(key, shape.findtext(key))
        pose = vector(collision.findtext('pose'))
        rotation = (Rotation.from_quat(pose[3:]) if len(pose) == 7
                    else Rotation.from_euler('xyz', pose[3:]))
        xyz = rotation.apply(collision_vertices(shape, WORLDS)) + pose[:3]
        if collision.get('name') == 'mill_static_collision_0':
            floor = xyz
        else:
            solids.append(xyz)
    return occupancy(solids, floor)


@pytest.mark.skipif(not (WORLDS / 'lab_twin' / URDF).exists(), reason='Private lab not imported')
@pytest.mark.parametrize('full', [True, False])
def test_imported_lab(tmp_path, full):
    """Require a single robot, one floor, complete assets and identical occupied cells."""
    grid, origin = generate_lab(WORLDS, tmp_path, SPAWN, full, full)
    world = ET.parse(tmp_path / 'lab.sdf').find('world')
    assert len(world.findall("model[@name='flow_base']")) == 1
    assert world.find("model[@name='ground_plane']") is None
    base = vector(world.findtext("model[@name='flow_base']/pose"))
    assert base[[0, 1, 5]] == pytest.approx(SPAWN)
    room = world.find("model[@name='rolling_mill_lab_static']/link")
    assert len(room.findall('visual')) == (337 if full else 335)
    count = len(room.findall('collision'))
    assert count == 1570 if full else 0 < count < 600
    assert all(Path(e.text.removeprefix('file://')).is_file() for e in room.iter('uri'))
    assert room.find("collision[@name='mill_static_collision_0']/surface/friction") is not None
    projected, xy = projected_room(room)
    np.testing.assert_array_equal(projected, grid)
    np.testing.assert_allclose(xy, origin)
    meta = yaml.safe_load((tmp_path / 'lab.yaml').read_text())
    assert meta['resolution'] == 0.05
    assert meta['origin'] == pytest.approx([*origin, 0])
    assert (tmp_path / meta['image']).read_bytes().split(b'\n', 3)[3] == grid[::-1].tobytes()
    for x in (-.75, 0, .65):
        check_spawn(grid, origin, (x, -.85, math.pi / 2), FOOTPRINT, .02)
    with pytest.raises(ValueError, match='overlaps'):
        check_spawn(grid, origin, (0, -.967, math.pi / 2), FOOTPRINT, .02)
