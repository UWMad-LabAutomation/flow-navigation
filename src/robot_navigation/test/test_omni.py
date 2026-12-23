# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Check the shared footprint, grid and paired planner/controller configuration."""

import json
from pathlib import Path

import yaml


CONFIG = Path(__file__).resolve().parents[1] / 'config'


def test_both_maps_retain_travel_envelope():
    """Keep the same 5 cm grid, padded geometry and selective clearing on both maps."""
    params = yaml.safe_load((CONFIG / 'nav2_flow_params.yaml').read_text())
    for name in ('local_costmap', 'global_costmap'):
        grid = params[name][name]['ros__parameters']
        assert grid['resolution'] == 0.05
        assert grid['footprint_padding'] == 0.02
        assert json.loads(grid['footprint']) == [
            [0.34, 0.38], [0.34, -0.38], [-0.28, -0.38], [-0.28, 0.38]]
        assert grid['plugins'] == ['static_layer', 'obstacle_layer', 'inflation_layer']
        layer = grid['obstacle_layer']
        assert layer['plugin'] == 'robot_costmap_plugins::ObservedObstacleLayer'
        assert layer['scan']['raytrace_min_range'] == 0.25


def test_omni_overlay_preserves_default_transit_mode():
    """Switch the forward bias together with the global planner."""
    base = yaml.safe_load((CONFIG / 'nav2_flow_params.yaml').read_text())
    omni = yaml.safe_load((CONFIG / 'nav2_omni.yaml').read_text())
    assert set(omni) == {'planner_server', 'controller_server'}
    planner = omni['planner_server']['ros__parameters']['GridBased']
    assert planner['plugin'] == 'robot_costmap_plugins::OmniPlanner'
    assert not planner['smooth_path'] and not planner['allow_unknown']
    assert base['planner_server']['ros__parameters']['GridBased']['plugin'].endswith('Hybrid')
    transit = base['controller_server']['ros__parameters']['FollowPath']
    side = omni['controller_server']['ros__parameters']['FollowPath']
    for critic in ('ForwardTravelCritic', 'PathAngleCritic', 'PreferForwardCritic'):
        assert transit[critic]['enabled'] and not side[critic]['enabled']
    assert side['PathAlignCritic']['use_path_orientations']
    assert side['vy_max'] == 0.20
    for settings in [transit, side]:
        assert settings['CostCritic']['consider_footprint']
    assert side['CostCritic']['trajectory_point_step'] == 1
    assert transit['CostCritic']['near_collision_cost'] == 100


def test_lab_speed_and_soft_clearance_are_controller_only():
    """Only speed up guarded Omni, without changing acceleration or the safety chain."""
    lab = yaml.safe_load((CONFIG / 'nav2_lab_omni.yaml').read_text())
    assert set(lab) == {'controller_server'}
    follow = lab['controller_server']['ros__parameters']['FollowPath']
    assert set(follow) == {'vx_max', 'vx_min', 'vy_max', 'wz_max', 'az_max',
                           'HeightCritic', 'PathFollowCritic', 'GoalCritic', 'GoalAngleCritic'}
    # The camera cannot see behind the base: reverse stays a small nudge.
    assert -.10 <= follow['vx_min'] <= 0
    assert follow['wz_max'] <= 3.14 and follow['az_max'] <= 3.0
    assert .20 < follow['vy_max'] <= follow['vx_max'] <= .63
    assert 0 < follow['HeightCritic']['clearance_margin'] <= .05
    assert 0 < follow['HeightCritic']['clearance_reserve'] < follow['HeightCritic'][
        'clearance_margin']
    assert follow['HeightCritic']['clearance_weight'] > 0
