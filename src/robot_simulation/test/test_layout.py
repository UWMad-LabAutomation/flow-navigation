# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Check the traced layout is closed, connected through its doors, and keeps people out."""

import math
from pathlib import Path

import xml.etree.ElementTree as ET

import numpy as np
import pytest
from robot_simulation.lab_scene import generate_lab, RESOLUTION, URDF
from robot_simulation.layout import (
    add_lines, default_people, GLASS, load_layout, to_world, triangulate, wall_rectangles,
    wall_segments, window_spans, world_pose,
)
from robot_simulation.person import check_person, parse_people, person_model, room_keepout
from scipy import ndimage as ndi

WORLDS = Path(__file__).resolve().parents[1] / 'worlds'
SPAWN = (-2.6, 0.9, -math.pi / 2)
needs_lab = pytest.mark.skipif(not (WORLDS / 'lab_twin' / URDF).exists(),
                               reason='Private lab not imported')


def test_walls_never_cover_floor_or_openings():
    """Walls fill the gaps between spaces and leave every doorway clear."""
    spec = load_layout(WORLDS, 'mse_lab_approx')
    free = list(spec['spaces'].values()) + list(spec['openings'].values())
    for a0, b0, a1, b1 in wall_rectangles(spec):
        for x0, y0, x1, y1 in free:
            assert not (x0 + 1e-6 < a1 and a0 < x1 - 1e-6 and y0 + 1e-6 < b1 and b0 < y1 - 1e-6)
    # Doors are 1 m, except the 2 m double door.
    widths = {k: min(r[2] - r[0], r[3] - r[1]) for k, r in spec['openings'].items()}
    assert widths['double_door'] == pytest.approx(0.2)
    assert max(spec['openings']['double_door'][2] - spec['openings']['double_door'][0], 0) == 2.0


def test_plan_rotation_keeps_the_lab_door_in_place():
    """Plan west is lab south, and the door centre stays at the lab's door."""
    x0, y0, x1, y1 = to_world((-0.5, -0.5, 0.5, 0.5))
    assert ((x0 + x1) / 2, (y0 + y1) / 2) == pytest.approx((-1.75, -2.22))
    assert world_pose((-1.0, 0.0, 0.0))[:2] == pytest.approx((-1.75, -3.22))


@needs_lab
def test_every_space_is_reachable_and_closed(tmp_path):
    """The robot can reach each space from the lab, and the loop does not leak outside."""
    spec = load_layout(WORLDS, 'mse_lab_approx')
    grid, origin = generate_lab(WORLDS, tmp_path, SPAWN, layout='mse_lab_approx')
    labels, _ = ndi.label(ndi.binary_erosion(grid == 254, iterations=int(0.35 / RESOLUTION)))

    def label(x, y):
        return labels[int((y - origin[1]) / RESOLUTION), int((x - origin[0]) / RESOLUTION)]

    start = label(*SPAWN[:2])
    assert start
    for name, rectangle in spec['spaces'].items():
        x0, y0, x1, y1 = to_world(rectangle)
        reached = label((x0 + x1) / 2, (y0 + y1) / 2) == start
        # The middle rooms have windows only, so nobody can enter them.
        assert reached != (name == 'inner_block'), name
    # The chamfers open triangles at the block's corners, and the notch a recess.
    for east, north in ((-8.1, 10.4), (-8.1, 2.5), (-2.9, 10.3)):
        x, y = to_world((east, north, east, north))[:2]
        assert label(x, y) == start, (east, north)
    # The map corner outside every wall stays unreachable.
    assert label(origin[0] + 0.5, origin[1] + 0.5) != start


@needs_lab
def test_people_stay_out_of_the_lab_room(tmp_path):
    """Default people are accepted, and any pose touching the rolling-mill room is refused."""
    spec = load_layout(WORLDS, 'mse_lab_approx')
    generate_lab(WORLDS, tmp_path, SPAWN, people=parse_people(default_people(spec)),
                 layout='mse_lab_approx')
    for bad in ((-1.0, 0.0, 0.0), (-1.75, -2.3, 0.0), (0.0, -2.1, 0.0)):
        with pytest.raises(ValueError, match='off limits'):
            generate_lab(WORLDS, tmp_path, SPAWN, people=[bad], layout='mse_lab_approx')
    keepout = [float(v) for v in (tmp_path / 'person_keepout.txt').read_text().split()]
    assert keepout[0] < -3.5 and keepout[2] > 1.8


def test_person_collisions_use_camera_supported_shapes():
    """The batched camera casts only box, sphere and cylinder, so no capsule collision."""
    model = person_model('person_0', (1.0, 2.0, 0.5))
    shapes = {c.find('geometry')[0].tag for c in model.iter('collision')}
    assert shapes <= {'box', 'sphere', 'cylinder'}
    assert model.findtext('link/kinematic') == 'true'
    top = max(float(c.findtext('pose').split()[2]) for c in model.iter('collision'))
    assert 1.5 < top < 1.8
    assert np.isfinite(float(model.findtext('link/inertial/mass')))
    keepout = (-3.6, -2.2, 1.8, 2.2)
    with pytest.raises(ValueError, match='off limits'):
        check_person((0.0, 0.0, 0.0), keepout, np.full((10, 10), 254), np.zeros(2), 1.0)
    assert room_keepout(np.array([[0., 0, 0], [1, 1, 0]]))[0] == pytest.approx(-0.2)


@needs_lab
def test_windows_are_glass_with_a_solid_sill_and_head(tmp_path):
    """Every window gets a sill, a head and a thin glass pane that sensors cannot see through."""
    spec = load_layout(WORLDS, 'mse_lab_approx')
    segments = wall_segments(spec)
    for index, items in window_spans(spec, segments).items():
        length = np.linalg.norm(segments[index][1] - segments[index][0])
        assert all(0 < s0 < s1 < length for s0, s1 in items)
    link = ET.Element('link')
    add_lines(link, WORLDS / 'lab_twin', tmp_path, spec)
    count = len(spec['windows'])
    assert len(link.findall(f"visual[@name='{GLASS}']")) == count
    panes = [c for c in link.findall('collision')
             if float(c.find('geometry/box').get('size').split()[1]) < .05]
    assert len(panes) == count
    heights = {round(float(p.find('geometry/box').get('size').split()[2]), 3) for p in panes}
    assert heights == {round(spec['window_head'] - spec['window_sill'], 3)}


def test_ceiling_covers_the_outline_exactly():
    """Ear clipping keeps the notch and chamfers: triangle areas sum to the polygon area."""
    spec = load_layout(WORLDS, 'mse_lab_approx')
    points = np.array(spec['walls']['outline']['points'])
    shoelace = abs(sum(a[0] * b[1] - b[0] * a[1]
                       for a, b in zip(points, np.roll(points, -1, 0)))) / 2
    triangles = sum(abs(np.cross(points[j] - points[i], points[k] - points[i])) / 2
                    for i, j, k in triangulate(points))
    assert triangles == pytest.approx(shoelace)
