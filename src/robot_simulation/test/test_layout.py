# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Check the traced layout is closed, connected through its doors, and keeps people out."""

import math
from pathlib import Path

import xml.etree.ElementTree as ET

import numpy as np
import pytest
from robot_simulation.lab_scene import check_spawn, generate_lab, RESOLUTION, URDF, vector
from robot_simulation.layout import (
    add_lines, cut_spans, default_people, furnishings, GLASS, load_layout, offset_polygon,
    to_world, triangulate, walkers, wall_rectangles, wall_segments, window_spans, world_pose,
)
from robot_simulation.person import (
    check_person, check_walker_spawn, parse_people, person_model, room_keepout,
)
from robot_simulation.person_walker import build_route, Route, Walk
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
        # Furnished rooms hold props, so probe an open spot in each instead of the middle.
        probe = {'room_150': (-0.6, 0.0), 'room_142': (5.9, 6.0), 'vestibule_142': (1.6, 6.0)}
        x0, y0, x1, y1 = to_world(probe[name] * 2 if name in probe else rectangle)
        reached = label((x0 + x1) / 2, (y0 + y1) / 2) == start
        # The middle rooms have windows only, so nobody can enter them.
        assert reached != (name == 'inner_block'), name
    # The chamfers open triangles at the block's corners, and the notch a recess.
    for east, north in ((-8.1, 10.4), (-8.1, 2.5), (-2.9, 10.3)):
        x, y = to_world((east, north, east, north))[:2]
        assert label(x, y) == start, (east, north)
    # Outside the floor plan is forbidden even for an isolated custom spawn.
    assert label(origin[0] + 0.5, origin[1] + 0.5) != start
    with pytest.raises(ValueError, match='overlaps'):
        check_spawn(grid, origin, (0., -10., 0.), [[.34, .38], [.34, -.38], [-.28, -.38],
                                                   [-.28, .38]], .02)
    layers = np.load(tmp_path / 'bands.npy')
    assert layers[tuple(np.floor(([0., -10.] - origin) / RESOLUTION).astype(int)[::-1])] == 7
    # Every free cell sits on the continuous friction surface, including thresholds.
    room = ET.parse(tmp_path / 'lab.sdf').find("world/model[@name='rolling_mill_lab_static']/link")
    floors = [c for c in room.iter('collision') if c.find('surface/friction') is not None]
    assert len(floors) == 1
    center = vector(floors[0].findtext('pose'))[:3]
    half = vector(floors[0].findtext('geometry/box/size')) / 2
    assert center[2] + half[2] == pytest.approx(0.)
    free = origin + (np.argwhere(grid == 254)[:, ::-1] + .5) * RESOLUTION
    assert (abs(free - center[:2]) <= half[:2] + 1e-9).all()


def test_walker_clearance_includes_segments_and_closing_leg():
    """Reserve the whole closed path, even between waypoints far from the start."""
    loop = [(0., 0.), (4., 0.), (4., 4.), (0., 4.)]
    for xy in ((0., 0.), (4., 2.), (2., 3.01), (-.5, 2.)):
        with pytest.raises(ValueError, match="^Can not spawn in person's path$"):
            check_walker_spawn(loop, (*xy, 0.))
    check_walker_spawn(loop, (2., 2., 0.))


@needs_lab
def test_people_stay_out_of_the_lab_room(tmp_path):
    """Default people are accepted, and any pose touching the rolling-mill room is refused."""
    spec = load_layout(WORLDS, 'mse_lab_approx')
    generate_lab(WORLDS, tmp_path, SPAWN, people=parse_people(default_people(spec)),
                 layout='mse_lab_approx', walkers=walkers(spec))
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
    assert model.findtext('link/gravity') == 'false'
    assert model.find('plugin') is None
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


def test_hallways_fit_a_person_and_the_robot_with_room_to_spare():
    """Person arms 0.56 m + robot envelope 0.76 m + 0.5 m gap + 0.5 m clearance."""
    spec = load_layout(WORLDS, 'mse_lab_approx')
    needed = 0.56 + 0.76 + 0.5 + 0.5
    for name in ('north_hall', 'west_hall', 'south_hall'):
        e0, n0, e1, n1 = spec['spaces'][name]
        assert min(e1 - e0, n1 - n0) >= needed, name


@needs_lab
def test_doors_headers_and_assets(tmp_path):
    """Four closed doors sit on diagonal walls, openings get lintels, and every file exists."""
    spec = load_layout(WORLDS, 'mse_lab_approx')
    segments = wall_segments(spec)
    cuts = cut_spans(spec, segments)
    doors = [(i, c) for i, items in cuts.items() for c in items if c[2] == 'door']
    assert len(doors) == len(spec['doors']) == 4
    for index, _ in doors:
        a, b = segments[index][:2]
        delta = np.abs(b - a)
        assert delta.min() > 0.5, 'doors belong on the chamfered walls'
    generate_lab(WORLDS, tmp_path, SPAWN, layout='mse_lab_approx')
    world = ET.parse(tmp_path / 'lab.sdf').find('world')
    room = world.find("model[@name='rolling_mill_lab_static']/link")
    handles = [e for e in room.iter('uri') if e.text.endswith('chrome_box4.obj')]
    assert len(handles) == len(doors) + len(spec['wall_doors'])
    glass = [v for v in room.findall('visual')
             if v.findtext('material/ambient') == '0.35 0.55 0.75 1']
    assert len(glass) == len(spec['windows']) + len(spec['extinguisher_cases'])
    assert all(Path(e.text.removeprefix('file://')).is_file() for e in room.iter('uri'))


@needs_lab
def test_pillar_stands_in_open_floor(tmp_path):
    """A round pillar has at least 1.5 m of free floor around it in every direction."""
    spec = load_layout(WORLDS, 'mse_lab_approx')
    grid, origin = generate_lab(WORLDS, tmp_path, SPAWN, layout='mse_lab_approx')
    pillar = spec['pillars'][0]
    x0, y0 = to_world((*pillar['center'], *pillar['center']))[:2]
    radius = pillar['diameter'] / 2
    rows, cols = np.indices(grid.shape)
    distance = np.hypot(origin[0] + (cols + .5) * RESOLUTION - x0,
                        origin[1] + (rows + .5) * RESOLUTION - y0)
    assert (grid[distance < radius - RESOLUTION] == 0).all()
    ring = (distance > radius + RESOLUTION) & (distance < 1.5)
    assert (grid[ring] == 254).all()


def test_ceiling_overhangs_the_walls():
    """The grown ceiling outline contains the wall lines with the requested margin."""
    spec = load_layout(WORLDS, 'mse_lab_approx')
    points = np.array(spec['walls']['outline']['points'])
    grown = offset_polygon(points, 0.1)
    area = [abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(p, np.roll(p, -1, 0)))) / 2
            for p in (points, grown)]
    assert area[1] > area[0]
    assert len(triangulate(grown)) == len(grown) - 2


def test_route_is_a_smooth_loop_walked_at_constant_speed():
    """Arcs and straights are sampled evenly, so 1.2 m/s is 1.2 m/s everywhere and wraps."""
    route = Route(build_route([(0, 0, .5), (6, 0, .5), (6, 4, .5), (0, 4, .5)]))
    assert route.length == pytest.approx(20 - 4 * 0.5 * (2 - math.pi / 2), abs=.1)
    previous = np.array(route.pose_at(0)[:2])
    yaw = route.pose_at(0)[2]
    for step in range(1, 2000):
        x, y, heading = route.pose_at(step * 1.2 * 0.05)
        assert np.hypot(*(np.array([x, y]) - previous)) == pytest.approx(0.06, abs=0.003)
        assert abs((heading - yaw + math.pi) % (2 * math.pi) - math.pi) < 0.155
        previous, yaw = np.array([x, y]), heading
    assert route.pose_at(route.length)[:2] == pytest.approx(route.pose_at(0)[:2])


@needs_lab
def test_walker_hugs_walls_without_touching_them(tmp_path):
    """The walking route keeps about 10 cm from the walls, never touches, and skips the lab."""
    spec = load_layout(WORLDS, 'mse_lab_approx')
    grid, origin = generate_lab(WORLDS, tmp_path, SPAWN, layout='mse_lab_approx',
                                walkers=walkers(spec))
    walker = walkers(spec)[0]
    assert walker['speed'] == pytest.approx(0.6)
    route = Route(build_route(walker['points']))
    assert route.shuttle and np.ptp(route.loop[:, 0]) == pytest.approx(0.)
    assert route.pose_at(1.)[2] - route.pose_at(route.length - 1.)[2] == pytest.approx(-math.pi)
    walk = Walk(route, .6, 0.)
    for _ in range(400):
        x, y, _ = walk.step(.05, (-2.16, -9., math.pi/2))
    assert x == pytest.approx(-2.16) and y == pytest.approx(-11., abs=.03)
    assert walk.velocity == 0.
    distance = ndi.distance_transform_edt(grid != 0) * RESOLUTION
    gaps = np.array([distance[int((y - origin[1]) / RESOLUTION),
                              int((x - origin[0]) / RESOLUTION)] - 0.28
                     for x, y in route.loop])
    assert gaps.min() > 0.07
    assert 0.10 < np.median(gaps) < 0.20
    assert (tmp_path / 'person_route_0.json').is_file()
    world = ET.parse(tmp_path / 'lab.sdf').find('world')
    plugin = world.find("model[@name='person_0']/plugin")
    assert plugin.get('filename') == 'gz-sim-python-system-loader-system'
    assert plugin.findtext('module_name') == 'robot_simulation.person_walker'
    assert float(plugin.findtext('speed')) == pytest.approx(0.6)
    # A route through the lab room is refused.
    through = [(-1.0, -1.0, .3), (-1.0, 1.0, .3), (1.0, 1.0, .3), (1.0, -1.0, .3)]
    with pytest.raises(ValueError, match='off limits'):
        generate_lab(WORLDS, tmp_path, SPAWN, layout='mse_lab_approx',
                     walkers=[{'points': through, 'speed': 1.2, 'start': 0.0}])


def _bounds(item):
    xs, ys = zip(*item['corners'])
    return min(xs), min(ys), max(xs), max(ys)


def test_furniture_fits_its_room_without_overlap():
    spec = load_layout(WORLDS, 'mse_lab_approx')
    placed = furnishings(spec)
    assert {p['room'] for p in placed} == set(spec['rooms']) - {spec['fitout']['room']}
    for p in placed:
        x0, y0, x1, y1 = _bounds(p)
        r = spec['rooms'][p['room']]
        assert x0 >= r[0] - 0.005 and y0 >= r[1] - 0.005, p['item']
        assert x1 <= r[2] + 0.005 and y1 <= r[3] + 0.005, p['item']
    for i, a in enumerate(placed):
        for b in placed[i + 1:]:
            if a['room'] != b['room']:
                continue
            ax0, ay0, ax1, ay1 = _bounds(a)
            bx0, by0, bx1, by1 = _bounds(b)
            overlap = (min(ax1, bx1) - max(ax0, bx0) > 0.005
                       and min(ay1, by1) - max(ay0, by0) > 0.005)
            assert not overlap, (a['item'], b['item'])


@needs_lab
def test_open_benches_stay_visible_and_solid_without_decorations(tmp_path):
    """Keep equipment on the three open benches at the height of the drawn primitives."""
    spec = load_layout(WORLDS, 'mse_lab_approx')
    placed = furnishings(spec, solid_only=True)
    benches = [p for p in placed if p['item']['type'] == 'bench']
    assert [len(p['item']['on']) for p in benches] == [2, 3, 3]
    generate_lab(WORLDS, tmp_path, SPAWN, layout='mse_lab_approx', furnish=False)
    world = ET.parse(tmp_path / 'lab.sdf').find('world')
    visuals = world.findall("model[@name='lab_furnishings']/link/visual")
    assert len(visuals) == sum(len(p['parts']) for p in placed)
    room = world.find("model[@name='rolling_mill_lab_static']/link")
    boxes = [(vector(c.findtext('pose')), vector(c.findtext('geometry/box/size')))
             for c in room.iter('collision') if c.find('geometry/box') is not None]
    for bench, expected in zip(benches, (1.53, 1.468, 1.468)):
        xy = bench['world'][:2]
        heights = [p[2] + size[2] / 2 for p, size in boxes if np.allclose(p[:2], xy)]
        assert heights == pytest.approx([expected], abs=.001)


def _top(parts):
    top = 0.0
    for part in parts:
        z = part['pos'][2]
        if part['shape'] == 'box':
            top = max(top, z + part['size'][2] / 2)
        elif part['shape'] == 'cylinder':
            top = max(top, z + max(part['size'][1] / 2, part['size'][0]))
        else:
            top = max(top, z + part['size'][0])
    return top


def test_furniture_keeps_tall_items_off_windows_and_doors():
    spec = load_layout(WORLDS, 'mse_lab_approx')
    spots = [(w[0], w[1]) for w in spec['windows']] + [(d[0], d[1]) for d in spec['doors']]
    for p in furnishings(spec):
        x0, y0, x1, y1 = _bounds(p)
        for e, n in spots:
            near = x0 - 0.3 < e < x1 + 0.3 and y0 - 0.3 < n < y1 + 0.3
            # Low items under a window are fine; anything taller than the sill is not.
            assert not (near and _top(p['parts']) > 0.9), (p['item'], e, n)


@needs_lab
def test_room_150_route_has_room_for_the_robot(tmp_path):
    """An 0.8 m wide robot can drive from the lab door through the props to the west door."""
    spec = load_layout(WORLDS, 'mse_lab_approx')
    grid, origin = generate_lab(WORLDS, tmp_path, SPAWN, layout='mse_lab_approx')
    labels, _ = ndi.label(ndi.binary_erosion(grid == 254, iterations=round(0.4 / RESOLUTION)))

    def label(east, north):
        x, y = to_world((east, north, east, north))[:2]
        return labels[int((y - origin[1]) / RESOLUTION), int((x - origin[0]) / RESOLUTION)]

    start = labels[int((SPAWN[1] - origin[1]) / RESOLUTION),
                   int((SPAWN[0] - origin[0]) / RESOLUTION)]
    assert start
    # The lab door, the gap east of the island, the corridor south of it, the west side and
    # the doorway into the hall.
    for point in ((-0.2, 0.0), (-1.1, 0.4), (-1.1, -1.0), (-2.0, -1.0), (-3.0, -1.0), (-3.0, 0.4),
                  (-3.0, 1.7), (-3.5, 1.7), (-4.5, 1.7)):
        assert label(*point) == start, point
    assert len(spec['props']) >= 4


def test_back_of_room_150_is_filled_and_sealed():
    """Old machines fill the sealed back of room 150 and never overlap the solid props."""
    spec = load_layout(WORLDS, 'mse_lab_approx')
    back = [p for p in furnishings(spec) if p['room'] == 'room_150_back']
    assert len(back) >= 5
    rects = [prop['rect'] for prop in spec['props']]
    for p in back:
        x0, y0, x1, y1 = _bounds(p)
        for e0, n0, e1, n1 in rects:
            overlap = min(x1, e1) - max(x0, e0) > 0.005 and min(y1, n1) - max(y0, n0) > 0.005
            assert not overlap, (p['item'], (e0, n0, e1, n1))


@needs_lab
def test_nothing_can_drive_into_the_back_of_room_150(tmp_path):
    """No free cell connects the route to the south of the props, even with no robot margin."""
    grid, origin = generate_lab(WORLDS, tmp_path, SPAWN, layout='mse_lab_approx')
    labels, _ = ndi.label(grid == 254)

    def label(east, north):
        x, y = to_world((east, north, east, north))[:2]
        return labels[int((y - origin[1]) / RESOLUTION), int((x - origin[0]) / RESOLUTION)]

    start = labels[int((SPAWN[1] - origin[1]) / RESOLUTION),
                   int((SPAWN[0] - origin[0]) / RESOLUTION)]
    assert label(-0.8, -1.0) == start
    # Cells just behind the props are free floor, but not connected to the route.
    for point in ((-3.2, -3.4), (-2.2, -3.4), (-1.0, -3.4), (-0.3, -3.4)):
        assert label(*point) != start, point


@needs_lab
def test_models_boxes_and_edm_are_solid_and_drawn(tmp_path):
    """Fuel models, the electrical box and the EDM tank block the map, and meshes are drawn."""
    spec = load_layout(WORLDS, 'mse_lab_approx')
    grid, origin = generate_lab(WORLDS, tmp_path, SPAWN, layout='mse_lab_approx')

    def cell(east, north):
        x, y = to_world((east, north, east, north))[:2]
        return grid[int((y - origin[1]) / RESOLUTION), int((x - origin[0]) / RESOLUTION)]

    vending = [m for m in spec['models'] if m['model'] == 'VendingMachine']
    assert len(vending) == 2
    for item in spec['models']:
        assert cell(*item['at']) == 0, item
    for item in spec['electrical_boxes']:
        east, north = item['at']
        ne, nn = item['normal']
        assert cell(east + ne * 0.07, north + nn * 0.07) == 0, item
    # The EDM machine's tank is on the lab wall and its front corridor stays free.
    assert cell(7.2, 6.7) == 0 and cell(5.9, 6.7) == 254
    world = ET.parse(tmp_path / 'lab.sdf').find('world')
    visuals = world.findall("model[@name='fuel_models']/link/visual")
    assert len(visuals) == (len(spec['models']) + len(spec['extinguisher_cases'])
                            + len(spec['fitout']['models']))
    uris = [e.text for e in world.iter('uri')]
    assert any(u.endswith('VendingMachine.obj') for u in uris)
    assert all(Path(u.removeprefix('file://')).is_file() for u in uris if u.startswith('file://'))


@needs_lab
def test_open_142_rooms_stay_drivable_for_the_robot(tmp_path):
    """An 0.8 m robot can drive from the north door through the vestibule into room 142."""
    grid, origin = generate_lab(WORLDS, tmp_path, SPAWN, layout='mse_lab_approx')
    labels, _ = ndi.label(ndi.binary_erosion(grid == 254, iterations=round(0.4 / RESOLUTION)))

    def label(east, north):
        x, y = to_world((east, north, east, north))[:2]
        return labels[int((y - origin[1]) / RESOLUTION), int((x - origin[0]) / RESOLUTION)]

    start = label(1.5, 11.5)
    assert start
    for point in ((1.6, 9.5), (1.6, 6.3), (1.6, 3.0), (3.05, 6.3), (3.6, 6.3),
                  (5.9, 8.5), (5.9, 6.4), (5.9, 5.0), (6.2, 3.0)):
        assert label(*point) == start, point


def test_chamfer_walls_end_at_the_wall_faces_they_meet():
    """Corner-cut diagonals are mitred like the block's chamfers, with no flush stubs."""
    spec = load_layout(WORLDS, 'mse_lab_approx')
    cuts = [line for name, line in spec['walls'].items() if name.startswith('corner_cut_')]
    assert len(cuts) == 2
    t = spec['wall_thickness']
    for line in cuts:
        assert line['mitre'] and not line.get('flush')
    for segment in wall_segments(spec)[-2:]:
        assert abs(segment[2] - t / 2 * math.tan(math.pi / 8)) < 1e-9
        assert abs(segment[3] - t / 2 * math.tan(math.pi / 8)) < 1e-9


@needs_lab
def test_corner_cut_floor_stays_on_the_free_side_and_edm_is_not_hidden(tmp_path):
    """Only the free triangle of a chamfered corner is floored, and the EDM tank is drawn."""
    generate_lab(WORLDS, tmp_path, SPAWN, layout='mse_lab_approx')
    assert len(list(tmp_path.glob('floor_cut_*.obj'))) == 2
    room = ET.parse(tmp_path / 'lab.sdf').find("world/model[@name='rolling_mill_lab_static']/link")
    water = [v for v in room.findall('visual')
             if v.findtext('material/ambient') == '0.35 0.60 0.85 1']
    assert len(water) == 1


@needs_lab
def test_hall_floors_are_tiled_and_rooms_keep_concrete(tmp_path):
    """Only the loop hallways use the 1 ft tile; its texture is copied beside the meshes."""
    spec = load_layout(WORLDS, 'mse_lab_approx')
    generate_lab(WORLDS, tmp_path, SPAWN, layout='mse_lab_approx')
    assert set(spec['tile_floors']) == {'north_hall', 'nw_lobby', 'west_hall', 'sw_lobby',
                                        'south_hall', 'inner_block'}
    # The block's chamfered corners show tile, with its own outline in concrete on top.
    assert spec['concrete_islands'] == ['outline']
    assert len(list(tmp_path.glob('floor_island_*.obj'))) == 1
    assert (tmp_path / 'hall_tile.png').is_file()
    assert 'map_Kd hall_tile.png' in (tmp_path / 'hall_tile.mtl').read_text()
    tiled = [p for p in tmp_path.glob('*.obj') if 'hall_tile' in p.read_text()]
    floored = [p for p in tmp_path.glob('*.obj') if 'usemtl floor' in p.read_text()]
    assert len(tiled) >= len(spec['tile_floors'])
    assert floored


def test_tile_texture_is_one_diagonal_repeat():
    """The texture covers one repeat of 1 ft tiles turned 45 degrees."""
    from robot_simulation.layout import TILE_PERIOD, tile_uv
    assert TILE_PERIOD == pytest.approx(0.3048 * math.sqrt(2))
    assert tile_uv((TILE_PERIOD, 2 * TILE_PERIOD), (0, 0, 1)) == pytest.approx((1.0, 2.0))
    from PIL import Image
    image = Image.open(WORLDS / 'props' / 'hall_tile' / 'hall_tile.png')
    assert image.size[0] == image.size[1]


def test_extinguisher_case_is_set_into_the_wall():
    """The niche is cut in the wall pieces and the case sits centred before the machines."""
    from robot_simulation.layout import case_wall_pieces
    spec = load_layout(WORLDS, 'mse_lab_approx')
    case = spec['extinguisher_cases'][0]
    vending = [m for m in spec['models'] if m['model'] == 'VendingMachine']
    south_edge = min(m['at'][1] for m in vending) - 0.4568
    assert case['at'][1] == pytest.approx(south_edge / 2, abs=0.05)
    pieces = [p for p in (case_wall_pieces(r, case) for r in wall_rectangles(spec)) if p]
    assert len(pieces) == 1
    # The wall is only drawn behind the niche, and above and below it.
    middle = [q for q in pieces[0] if 0.45 < q[2] and q[1] < 1.15 and q[0][3] - q[0][1] < 0.4]
    assert middle
    for rect, z0, z1 in middle:
        assert rect[2] - rect[0] == pytest.approx(0.1 - 0.085)


@needs_lab
def test_north_hall_crates_and_machine_are_solid_and_leave_the_hall_clear(tmp_path):
    """The wrapped crates and machine block the map but leave a 0.8 m robot lane."""
    spec = load_layout(WORLDS, 'mse_lab_approx')
    grid, origin = generate_lab(WORLDS, tmp_path, SPAWN, layout='mse_lab_approx')

    def cell(east, north):
        x, y = to_world((east, north, east, north))[:2]
        return grid[int((y - origin[1]) / RESOLUTION), int((x - origin[0]) / RESOLUTION)]

    for east in (0.9, 2.4, 3.85):
        assert cell(east, 12.6) == 0, east
        assert cell(east, 11.6) == 254, east
    wrapped = [p for p in spec['props'] if p['type'] == 'wrapped']
    assert len(wrapped) == 2
    world = ET.parse(tmp_path / 'lab.sdf').find('world')
    assert world is not None


def test_electrical_boxes_sit_where_asked():
    """One box by the closet's corner in room 150, one on the lab wall south of its door."""
    spec = load_layout(WORLDS, 'mse_lab_approx')
    boxes = {tuple(b['at']): tuple(b['normal']) for b in spec['electrical_boxes']}
    assert boxes == {(-2.65, 2.4): (0, -1), (0.0, -1.0): (-1, 0)}


@needs_lab
def test_middle_rooms_are_roofed_and_hallways_only_with_show_ceiling(tmp_path):
    """The middle block has a ceiling by default; the hallway roofs need show_ceiling."""
    generate_lab(WORLDS, tmp_path, SPAWN, layout='mse_lab_approx')
    assert [p.name for p in tmp_path.glob('ceiling_*.obj')] == ['ceiling_0.obj']
    shown = tmp_path / 'shown'
    shown.mkdir()
    generate_lab(WORLDS, shown, SPAWN, layout='mse_lab_approx', show_ceiling=True)
    assert len(list(shown.glob('ceiling_*.obj'))) > 1


@needs_lab
def test_room_129_is_dressed_without_collisions(tmp_path):
    """The window-less room is emptied of lab gear and dressed with drawn-only pieces."""
    spec = load_layout(WORLDS, 'mse_lab_approx')
    assert 'lab_129' not in spec['furnishings']
    fit = spec['fitout']
    room = spec['rooms'][fit['room']]
    assert not [w for w in spec['windows'] if room[0] <= w[0] <= room[2]
                and room[1] - 0.1 <= w[1] <= room[3] + 0.1 and w[1] != 10.45]
    for item in fit['items'] + fit['models']:
        east, north = item['at']
        assert room[0] <= east <= room[2] and room[1] < north < room[3], item
    generate_lab(WORLDS, tmp_path, SPAWN, layout='mse_lab_approx')
    for name in ('wall_liner', 'plank_deck', 'floor_mat', 'notice_group', 'notice_valley',
                 'notice_bowl'):
        assert (tmp_path / f'{name}.png').is_file(), name
    world = ET.parse(tmp_path / 'lab.sdf').find('world')
    models = world.findall("model[@name='fuel_models']/link/visual")
    assert {v.get('name').rsplit('_', 1)[0] for v in models} >= {'first_aid_cot', 'task_lamp'}


@needs_lab
def test_roof_false_removes_every_ceiling_and_light_panel(tmp_path):
    """With roof off there are no ceiling meshes and no light panel visuals."""
    generate_lab(WORLDS, tmp_path, SPAWN, show_ceiling=False, layout='mse_lab_approx',
                 roof=False)
    assert not list(tmp_path.glob('ceiling_*.obj'))
    assert 'layout_light' not in (tmp_path / 'lab.sdf').read_text()


@needs_lab
def test_room_129_has_no_slab_across_the_top_of_its_walls(tmp_path):
    """The rail at the top of the liner is a thin ring; nothing roofs the room by accident."""
    spec = load_layout(WORLDS, 'mse_lab_approx')
    x0, y0, x1, y1 = to_world(spec['rooms'][spec['fitout']['room']])
    generate_lab(WORLDS, tmp_path, SPAWN, layout='mse_lab_approx', roof=False)
    world = ET.parse(tmp_path / 'lab.sdf').find('world')
    checked = 0
    for item in world.iter('visual'):
        pose, size = item.findtext('pose'), item.findtext('geometry/box/size')
        if not pose or not size:
            continue
        dims = [float(v) for v in size.split()]
        if float(pose.split()[2]) > 2.5:
            checked += 1
            assert not (dims[0] > (x1 - x0) * 0.8 and dims[1] > (y1 - y0) * 0.8), (pose, size)
    assert checked


def test_room_129_doors_face_each_other_and_clear_the_furniture():
    """The bathroom and entrance doors are across from one another with free floor beside them."""
    spec = load_layout(WORLDS, 'mse_lab_approx')
    fit = spec['fitout']
    doors = [i for i in fit['items'] if i['item'] == 'door_frame']
    assert len(doors) == 2
    assert doors[0]['at'][1] == doors[1]['at'][1]
    room = spec['rooms'][fit['room']]
    assert {d['at'][0] for d in doors} == {room[0], room[2]}
    # Nothing else stands within a door's casing (0.45 + 0.08 m either side) on its wall.
    for door in doors:
        east, north = door['at']
        for item in fit['items'] + fit['models']:
            if item is door or item['item' if 'item' in item else 'model'] in ('table_lamp',):
                continue
            ie, inn = item['at']
            assert abs(ie - east) > 0.35 or abs(inn - north) > 0.6, (door, item)


def test_room_129_bed_head_is_on_the_north_wall_between_its_end_tables():
    """The bed head touches the north wall between its end tables; the chest is by the door."""
    spec = load_layout(WORLDS, 'mse_lab_approx')
    fit = spec['fitout']
    room = spec['rooms'][fit['room']]
    bed = next(m for m in fit['models'] if m['model'] == 'first_aid_cot')
    tables = sorted((m for m in fit['models'] if m['model'] == 'task_lamp'),
                    key=lambda m: m['at'][0])
    # The mesh's headboard is 1.19 m from its origin, towards plan north at this facing.
    assert bed['facing'] == 0
    assert bed['at'][1] + 1.19 == pytest.approx(room[3] - 0.02, abs=0.03)
    assert tables[0]['at'][0] < bed['at'][0] - 0.8 and tables[1]['at'][0] > bed['at'][0] + 0.8
    for table in tables:
        assert table['at'][1] > room[3] - 0.5
    chest = next(i for i in fit['items'] if i['item'] == 'storage_unit'
                 and i['at'][0] < room[0] + 1.0)
    assert chest['at'][0] == pytest.approx(room[0] + chest['depth'] / 2 + 0.005, abs=0.01)
    assert 4.62 <= chest['at'][1] - chest['width'] / 2 + 0.2 and chest['at'][1] < 6.03


@needs_lab
def test_show_ceiling_also_roofs_the_chamfer_corners_and_notch(tmp_path):
    """The block's rectangle is roofed too, so no triangle of the corners is left open."""
    generate_lab(WORLDS, tmp_path, SPAWN, layout='mse_lab_approx', show_ceiling=True)
    spec = load_layout(WORLDS, 'mse_lab_approx')
    names = list(spec['spaces'])
    x0, y0, x1, y1 = to_world(spec['spaces']['inner_block'])
    mesh = (tmp_path / f"ceiling_{names.index('inner_block') + 1}.obj").read_text()
    points = [tuple(float(v) for v in line.split()[1:3])
              for line in mesh.splitlines() if line.startswith('v ')]
    assert {round(p[0], 3) for p in points} == {round(min(x0, x1), 3), round(max(x0, x1), 3)}
    assert {round(p[1], 3) for p in points} == {round(min(y0, y1), 3), round(max(y0, y1), 3)}


@needs_lab
def test_show_ceiling_roofs_the_lobby_corner_cuts(tmp_path):
    """Each cut lobby corner has floor outside the space rectangles, so it gets a roof."""
    generate_lab(WORLDS, tmp_path, SPAWN, layout='mse_lab_approx', show_ceiling=True)
    spec = load_layout(WORLDS, 'mse_lab_approx')
    first = len(spec['spaces']) + 1
    for index in range(len(spec['corner_cuts'])):
        assert (tmp_path / f'ceiling_{first + index}.obj').is_file()
