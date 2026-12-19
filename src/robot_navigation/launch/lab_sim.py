# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Launch the imported rolling-mill room with matching Gazebo and Nav2 coordinates."""

import json
import math
from pathlib import Path
import re
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robot_navigation.lab_heights import configure, wait_recovery
from robot_simulation.lab_scene import check_spawn, generate_lab
import yaml


def roll_global_costmap(params):
    """Let goals lie beyond the part of the map seen so far."""
    params['global_costmap']['global_costmap']['ros__parameters'].update(
        {'rolling_window': True, 'width': 20, 'height': 20})


def _views(nav, output, slam):
    """Use lab-scale views without editing the user's Gazebo or maze RViz preferences."""
    config = yaml.safe_load((nav / 'config/flow_navigation.rviz').read_text())
    view = config['Visualization Manager']['Views']['Current']
    if slam:
        # The live map's frame is the starting pose, so keep "ahead at start" up.
        view.update({'Scale': 70, 'Angle': -math.pi / 2, 'X': 0.0, 'Y': 0.0})
    else:
        view.update({'Scale': 135, 'Angle': 0.0, 'X': -0.88, 'Y': -0.025})
    (output / 'lab.rviz').write_text(yaml.safe_dump(config, sort_keys=False))

    prefix = Path(get_package_prefix('gz_sim_vendor'))
    template = prefix / 'opt/gz_sim_vendor/share/gz/gz-sim8/gui/gui.config'
    if not template.is_file():
        return ''
    gui = re.sub(r'<camera_pose>.*?</camera_pose>',
                 '<camera_pose>-0.88 -0.50 8.7 0 1.515 1.57079633</camera_pose>',
                 template.read_text(), count=1)
    (output / 'gui.config').write_text(gui)
    return str(output / 'gui.config')


def _launch_lab(context):
    """Resolve overrides once for both the physical spawn and AMCL."""
    nav = Path(get_package_share_directory('robot_navigation'))
    worlds = Path(get_package_share_directory('robot_simulation')) / 'worlds'
    output = Path(tempfile.mkdtemp(prefix='flow_lab_'))
    spawn = tuple(float(LaunchConfiguration(key).perform(context))
                  for key in ('spawn_x', 'spawn_y', 'spawn_yaw'))
    if not all(map(math.isfinite, spawn)):
        raise ValueError('Lab spawn must have finite X, Y and yaw')
    ceiling = LaunchConfiguration('show_ceiling').perform(context) == 'true'
    full = LaunchConfiguration('full_collisions').perform(context) == 'true'
    slam = LaunchConfiguration('slam').perform(context) == 'true'
    hallway = LaunchConfiguration('hallway').perform(context) == 'true'
    grid, origin = generate_lab(worlds, output, spawn, ceiling, full, hallway)
    params = yaml.safe_load((nav / 'config/nav2_flow_params.yaml').read_text())
    cm = params['global_costmap']['global_costmap']['ros__parameters']
    travel = Path(get_package_share_directory('robot_description')) / 'urdf/lab_twin/travel.xacro'
    # Live mapping knows only the flat grid: no lab heights, rail or docks.
    layered = (not slam and travel.is_file()
               and LaunchConfiguration('robot_model').perform(context) != 'simple'
               and LaunchConfiguration('planner').perform(context) == 'omni')
    rail = None
    if layered:
        rail = configure(params, travel, output, origin, spawn)
    else:
        check_spawn(grid, origin, spawn, json.loads(cm['footprint']), cm['footprint_padding'])
    if slam:
        roll_global_costmap(params)
        (output / 'mapping_params.yaml').write_text(yaml.safe_dump(params))
    gui = _views(nav, output, slam)
    args = {name: LaunchConfiguration(name) for name in (
        'planner', 'slam', 'camera_fps', 'use_imu', 'gui', 'use_rviz', 'robot_model')}
    args.update({
        'map': str(output / 'lab.yaml'), 'world': str(output / 'lab.sdf'),
        'rviz_config': str(output / 'lab.rviz'), 'gz_gui_config': gui,
        'set_initial_pose': 'true', 'initial_x': str(spawn[0]), 'initial_y': str(spawn[1]),
        'initial_yaw': str(spawn[2]),
    })
    if slam:
        args['params_file'] = str(output / 'mapping_params.yaml')
    if layered:
        args['params_file'] = str(output / 'height_params.yaml')
    if layered or slam:
        # No blind backup: the camera cannot see behind the robot.
        trees = nav / 'behavior_trees'
        args['nav_to_pose_bt'] = wait_recovery(trees / 'navigate_holonomic.xml', output)
        args['nav_through_poses_bt'] = wait_recovery(
            trees / 'navigate_through_poses_holonomic.xml', output)
    actions = []
    if rail is not None:
        docks = str(nav / 'config/lab_docks.yaml')
        common = {'use_sim_time': True, 'height_file': rail['height_file'],
                  'position_at_zero': rail['position_at_zero'],
                  'height_offset': rail['height_offset']}
        # Rail motion needs clearance data, so these run only with height-aware checks.
        actions = [
            Node(package='robot_navigation', executable='rail_controller',
                 name='rail_controller', output='screen', parameters=[{
                     **common, 'stroke': rail['stroke'],
                     'monitor_sources': rail['monitor_sources'],
                     'monitor_min_heights': rail['monitor_min_heights'],
                     'monitor_max_heights': rail['monitor_max_heights']}]),
            Node(package='robot_navigation', executable='mode_manager',
                 name='mode_manager', output='screen',
                 parameters=[{**common, 'docks_file': docks}]),
            Node(package='robot_navigation', executable='dock_manager',
                 name='dock_manager', output='screen',
                 parameters=[{**common, 'docks_file': docks, 'stroke': rail['stroke'],
                              'transit_height_m': rail['beam_top_at_zero']}]),
        ]
    return actions + [
        LogInfo(msg=f'Lab height-aware collision checking = {layered}; '
                    f'rail control = {rail is not None}'),
        LogInfo(msg=f'Rolling mill lab | spawn (x, y, yaw) = {spawn} | files in {output}'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav / 'launch/navigation_launch.py')),
            launch_arguments=args.items()),
    ]


def generate_launch_description():
    """Set interactive defaults only for the lab launch."""
    return LaunchDescription([
        DeclareLaunchArgument('software_gl', default_value='1', choices=['0', '1']),
        DeclareLaunchArgument('planner', default_value='omni', choices=['omni', 'hybrid']),
        DeclareLaunchArgument('camera_fps', default_value='10'),
        DeclareLaunchArgument(
            'slam', default_value='false', choices=['true', 'false'],
            description='Start with an empty map and build a flat 2D grid from the camera.'),
        DeclareLaunchArgument(
            'hallway', default_value='false', choices=['true', 'false'],
            description='Replace the lab door with a 1 m wide hallway with four turns.'),
        DeclareLaunchArgument('use_imu', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('robot_model', default_value='auto'),
        DeclareLaunchArgument('spawn_x', default_value='-0.75', description='Map X in metres.'),
        DeclareLaunchArgument('spawn_y', default_value='-0.85', description='Map Y in metres.'),
        DeclareLaunchArgument('spawn_yaw', default_value=str(math.pi / 2),
                              description='Map yaw in radians.'),
        DeclareLaunchArgument('show_ceiling', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('full_collisions', default_value='false', choices=['true', 'false']),
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', LaunchConfiguration('software_gl')),
        OpaqueFunction(function=_launch_lab),
    ])
