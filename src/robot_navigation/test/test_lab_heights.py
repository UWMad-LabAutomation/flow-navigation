# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Test the lab turn against the imported geometry when available."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from robot_navigation.lab_heights import check_bounds, configure, wait_recovery
from robot_navigation.lateral_gate import LATERAL_CAP
from robot_navigation.rail_clearance import RailClearance
from robot_navigation.rail_navigation import load_docks
from robot_simulation.lab_scene import BANDS, generate_lab, URDF
from robot_simulation.layout import point_world
import yaml


NAV = Path(__file__).resolve().parents[1]
TRAVEL = NAV.parent / 'robot_description/urdf/lab_twin/travel.xacro'
WORLDS = NAV.parent / 'robot_simulation/worlds'


@pytest.mark.skipif(not TRAVEL.exists() or not (WORLDS / 'lab_twin' / URDF).exists(),
                    reason='Private lab or robot not imported')
def test_layout_height_checks_follow_diagonals_and_floor_edges(tmp_path):
    """Check Dock 4, diagonal walls and floor edges using the default lab collisions."""
    spawn = (-12.15, -10.32, 0.)
    _, origin = generate_lab(WORLDS, tmp_path, spawn, layout='mse_lab_approx',
                             full_collisions=True)

    def prepare(pose):
        params = yaml.safe_load((NAV / 'config/nav2_flow_params.yaml').read_text())
        return configure(params, TRAVEL, tmp_path, origin, pose)

    clearance = RailClearance(prepare(spawn)['height_file'])
    # Aim at the center of the tank opening, offset from the EDM and console
    # footprint. Reserve the entire configured stop region for the full stroke.
    edm = load_docks(NAV / 'config/lab_docks.yaml')['dock4']
    pose = (edm['x'], edm['y'], edm['yaw'])
    assert pose == pytest.approx((*point_world((6.40 - .58, 7.035)), math.pi / 2))
    assert clearance.rail_sweep_blocked(
        *pose, tolerance=(edm['position_tolerance'], edm['yaw_tolerance'])) is None
    with pytest.raises(ValueError, match='outside the map'):
        prepare((100., 100., 0.))
    for pose in (spawn, (-4.25, -10.32, 0.), (-12.35, -5.12, 0.)):
        assert clearance.rail_sweep_blocked(*pose) is None
    for pose in ((0., -10., 0.), (*point_world((-7.45, 9.75)), .5),
                 (*point_world((-3.25, 9.925)), .1)):
        with pytest.raises(ValueError, match='overlaps'):
            prepare(pose)
        assert clearance.blocked(*pose, 0.) is not None


def test_lab_recovery(tmp_path):
    """Both actions must avoid blind backup while leaving the original trees intact."""
    for name in ('navigate_holonomic.xml', 'navigate_through_poses_holonomic.xml'):
        source = NAV / 'behavior_trees' / name
        tree = ET.parse(wait_recovery(source, tmp_path))
        assert tree.find('.//BackUp') is None
        assert tree.find('.//Wait') is not None
        assert ET.parse(source).find('.//BackUp') is not None


@pytest.mark.skipif(not TRAVEL.exists() or not (WORLDS / 'lab_twin' / URDF).exists(),
                    reason='Private lab or robot not imported')
def test_mill_turn(tmp_path):
    """Check all headings between mill and bench and verify the shared parameters."""
    spawn = (.615, -.822, 1.333)
    grid, origin = generate_lab(WORLDS, tmp_path, spawn)
    masks = np.load(tmp_path / 'bands.npy')
    np.testing.assert_array_equal(masks != 0, grid == 0)
    params = yaml.safe_load((NAV / 'config/nav2_flow_params.yaml').read_text())
    rail = configure(params, TRAVEL, tmp_path, origin, spawn, [(0., 0., 1., 2.)])
    assert rail['stroke'] == pytest.approx(1.0)
    assert rail['position_at_zero'] == pytest.approx(.75)
    # The head camera is mounted on the fixed mast in the lab-twin URDF, so it stays put.
    assert rail['monitor_sources'] == ['leftarm_points', 'rail_points', 'rightarm_points']
    controller = params['controller_server']['ros__parameters']['FollowPath']
    planner = params['planner_server']['ros__parameters']['GridBased']
    assert controller['HeightCritic']['height_file'] == planner['height_file']
    assert 'HeightCritic' in controller['critics']
    smoother = params['velocity_smoother']['ros__parameters']
    limiter = params['planar_velocity_limiter']['ros__parameters']
    assert limiter['max_yaw_rate'] == pytest.approx(.8)
    assert limiter['lateral_zones'] == [0., 0., 1., 2.]
    assert 'LateralVelocityCritic' in controller['critics']
    assert controller['LateralVelocityCritic'] == {
        'lateral_zones': limiter['lateral_zones'], 'lateral_cap': LATERAL_CAP}
    assert smoother['max_velocity'][2] == pytest.approx(.8)
    assert smoother['min_velocity'][2] == pytest.approx(-.8)
    assert smoother['max_accel'][2] == pytest.approx(1.)
    assert smoother['max_decel'][2] == pytest.approx(-1.)
    monitor = params['collision_monitor']['ros__parameters']
    assert BANDS == ((1, 0, .35), (2, .35, .88), (4, .88, 2.))
    assert monitor['Rail']['sources_names'] == ['rail_points']
    assert monitor['Base']['sources_names'] == ['low']
    assert monitor['Elevator']['sources_names'] == ['middle', 'upper']
    assert monitor['rail_points']['min_height'] == pytest.approx(1.156, abs=1e-5)
    lines = iter((tmp_path / 'height_map.txt').read_text().splitlines())
    version, *header = next(lines).split()
    assert version == 'v2'
    assert float(header[5]) == pytest.approx(-.75) and float(header[6]) == pytest.approx(.25)
    for _ in range(int(header[4])):
        name, x, y, w, h, z0, z1, moving, size = next(lines).split()
        assert int(moving) == (name in ('Rail', 'LeftArm', 'RightArm'))
        center, half = np.array([x, y], float), np.array([w, h], float)
        items = [next(lines).split() for i in range(int(size))]
        labels = [item[0] for item in items]
        boxes = np.array([item[1:] for item in items], float)
        zs = np.array([item[5:7] for item in items], float)
        # Candidates must cover every height the component can reach.
        assert (zs[:, 0] <= float(z1) + (.25 if int(moving) else 0)).all()
        assert (zs[:, 1] >= float(z0) - (.75 if int(moving) else 0)).all()
        resting = (zs[:, 0] <= float(z1)) & (zs[:, 1] >= float(z0))
        labels = [label for label, keep in zip(labels, resting) if keep]
        boxes = boxes[resting]
        for xy in (spawn[:2], (.297815, -.849948), (.37, -.87)):
            for degree in range(360):
                check_bounds((*xy, math.radians(degree)), name, center - half,
                             center + half, labels, boxes)
        if name == 'Rail':
            with pytest.raises(ValueError, match='mill_static_collision_923'):
                check_bounds((1.06, -.8, math.radians(20)), name, center - half,
                             center + half, labels, boxes)


@pytest.mark.skipif(not TRAVEL.exists(), reason='Private lab or robot not imported')
def test_beam_top_height_reference():
    """Heights count from the floor to the top of the rail-holder box (1.302 m at travel)."""
    from robot_navigation.lab_heights import rail_model
    from robot_navigation.rail_motion import height_from_stroke, stroke_from_height
    rail = rail_model(TRAVEL)
    assert rail['beam_top_at_zero'] == pytest.approx(1.302, abs=1e-3)
    assert rail['height_offset'] == pytest.approx(.552, abs=1e-3)
    assert height_from_stroke(.75, rail['height_offset']) == pytest.approx(1.302, abs=1e-3)
    assert stroke_from_height(.88, rail['height_offset']) == pytest.approx(.328, abs=1e-3)
