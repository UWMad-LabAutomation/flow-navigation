# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Conservative FLOW limits for lab and depth-grid runs, pending hardware measurements."""


def configure_motion(params, *, live_grid=False):
    """Keep the command chain intact and allow room for a stop at the lab speed."""
    smoother = params['velocity_smoother']['ros__parameters']
    smoother.update(max_velocity=[.40, .30, .80], min_velocity=[-.05, -.30, -.80],
                    max_accel=[.6, .6, 1.], max_decel=[-.6, -.6, -1.],
                    velocity_timeout=.25)
    params['planar_velocity_limiter']['ros__parameters'].update(
        max_speed=.45, max_yaw_rate=.8, command_timeout=.2,
        yield_to_people=True, live_grid=live_grid)
    for name in ('local_costmap', 'global_costmap'):
        grid = params[name][name]['ros__parameters']
        grid['plugins'].insert(grid['plugins'].index('inflation_layer'), 'passing_layer')
        grid['passing_layer'] = {'plugin': 'robot_costmap_plugins::PassingLayer'}
    controller = params['controller_server']['ros__parameters']['FollowPath']
    controller.update(ax_min=-.6, ay_min=-.6, wz_max=.8, az_max=1.)
    controller['critics'].append('PassingCritic')
    controller['PassingCritic'] = {'cost_weight': 110.}
    params['planner_server']['ros__parameters']['GridBased'].update(
        allow_unknown=False, time_yaw_rate=.8)
    monitor = params['collision_monitor']['ros__parameters']
    monitor.update(source_timeout=.4)
    monitor['FootprintApproach'].update(simulation_time_step=.05, min_points=2)
