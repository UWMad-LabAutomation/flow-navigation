# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Shared localization, estimation, drive and navigation pipeline."""

import os
from pathlib import Path
import uuid

from ament_index_python.packages import get_package_share_directory
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription, OpaqueFunction,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from robot_navigation.launch_arguments import navigation_arguments


TF_REMAPS = [('/tf', 'tf'), ('/tf_static', 'tf_static')]


def _nav2_node(package, name, parameters, *, remap_cmd_vel=False):
    """Keep Nav2 frames relative and route velocity commands through the smoother."""
    remappings = TF_REMAPS + ([('cmd_vel', 'cmd_vel_nav')] if remap_cmd_vel else [])
    return Node(package=package, executable=name, name=name, parameters=parameters,
                remappings=remappings, output='screen')


def _navigation_servers(context, common_parameters):
    """Switch planning and path tracking together, leaving the transit defaults intact."""
    overrides = []
    lattice = []
    if LaunchConfiguration('planner').perform(context) == 'omni':
        overrides.append(os.path.join(
            get_package_share_directory('robot_navigation'), 'config', 'nav2_omni.yaml'))
        primitives = os.path.join(
            get_package_share_directory('nav2_smac_planner'), 'sample_primitives',
            '5cm_resolution', '0.5m_turning_radius', 'omni', 'output.json')
        if not os.path.isfile(primitives):
            raise FileNotFoundError(f'Missing Nav2 Omni primitives at {primitives}')
        lattice.append({'GridBased.lattice_filepath': primitives})
    if 'true' in (LaunchConfiguration('slam').perform(context),
                  LaunchConfiguration('allow_unknown').perform(context)):
        # A live or camera-built map has unseen cells that routes must be able to cross.
        lattice.append({'GridBased.allow_unknown': True})

    controller = common_parameters + overrides
    controller_overrides = LaunchConfiguration('controller_overrides').perform(context)
    if controller_overrides:
        controller.append(controller_overrides)
    return [
        _nav2_node('nav2_controller', 'controller_server', controller,
                   remap_cmd_vel=True),
        _nav2_node('nav2_planner', 'planner_server', common_parameters + overrides + lattice),
    ]


def _localization(context, sim_time_parameter, map_nodes):
    """Use a saved map with AMCL, or build the map while driving. Never both."""
    slam = LaunchConfiguration('slam').perform(context) == 'true'
    names = ['map_server', 'amcl']
    if LaunchConfiguration('localization').perform(context) == 'external':
        if slam:
            raise ValueError('slam:=true cannot be combined with localization:=external')
        names, map_nodes = ['map_server'], map_nodes[:1]
    elif slam:
        names = ['slam_toolbox']
        map_nodes = [Node(
            package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
            parameters=[
                os.path.join(get_package_share_directory('robot_navigation'),
                             'config', 'slam_mapping.yaml'),
                sim_time_parameter, {'use_lifecycle_manager': True},
            ],
            remappings=TF_REMAPS, output='screen',
        )]
    autostart = LaunchConfiguration('autostart').perform(context) == 'true'
    return map_nodes + [Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        parameters=[{'autostart': autostart, 'node_names': names},
                    sim_time_parameter],
        output='screen',
    )]


def _drive(context, sim_time_parameter, gazebo):
    if LaunchConfiguration('drive').perform(context) == 'mecanum':
        return []
    wall = LaunchConfiguration('use_sim_time').perform(context).lower() == 'false'
    if gazebo and wall:
        raise ValueError('Gazebo swerve requires use_sim_time:=true')
    root = Path(context.environment.get('FLOW_VENV_ROOT', Path(__file__).resolve().parents[3]
                                        / '.venv')).absolute()
    client, server = root / 'i2rt/bin/python', root / 'swerve/bin/python'
    if not (server.is_file() and client.is_file()):
        raise RuntimeError('Run bash src/robot_bringup/scripts/setup_i2rt.sh for drive:=swerve')
    session = {'FLOW_SIM_SESSION': uuid.uuid4().hex}
    rail = LaunchConfiguration('swerve_rail').perform(context) == 'true'
    offset = float(LaunchConfiguration('rail_offset').perform(context))
    stroke = float(LaunchConfiguration('rail_stroke').perform(context))
    profile = LaunchConfiguration('swerve_profile')
    settings = {'rail_enabled': rail, 'offset': offset, 'stroke': stroke}
    params = [sim_time_parameter]
    actions = []
    if wall:
        actions.append(ExecuteProcess(
            cmd=[str(server), '-m', 'robot_simulation.swerve_server', '--wall',
                 '--profile', profile, '--stroke', str(stroke), '--offset', str(offset)],
            additional_env=session, output='screen', on_exit=Shutdown(reason='emulator exited')))
    else:
        params.append({**settings, 'swerve_python': str(server), 'profile': profile})
    return actions + [
        Node(package='robot_simulation', executable='inertial_measurements', parameters=params,
             additional_env=session, output='screen', on_exit=Shutdown(reason='drive IO exited')),
        Node(package='robot_bringup', executable='flow_base_bridge', output='screen',
             additional_env=session, on_exit=Shutdown(reason='swerve bridge exited'),
             parameters=[sim_time_parameter, {**settings, 'client_python': str(client)}]),
    ]


def navigation_core(simulation=None, *, inputs=None, live_grid=False):
    """Reuse the full Nav2 pipeline with simulation or an existing sensor stack."""
    navigation_share = get_package_share_directory('robot_navigation')

    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    nav_to_pose_bt = LaunchConfiguration('nav_to_pose_bt')
    sim_time_parameter = {
        'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
    }
    common_parameters = [params_file, sim_time_parameter]

    lifecycle_navigation = [
        'controller_server',
        'planner_server',
        'smoother_server',
        'behavior_server',
        'bt_navigator',
        'waypoint_follower',
        'velocity_smoother',
        'collision_monitor',
    ]

    map_server = _nav2_node('nav2_map_server', 'map_server', [
        params_file, {'yaml_filename': map_file, **sim_time_parameter},
    ])

    localization_scan = Node(
        package='robot_navigation',
        executable='localization_scan',
        name='localization_scan',
        parameters=common_parameters,
        output='screen',
    )

    amcl = _nav2_node('nav2_amcl', 'amcl', common_parameters + [{
        'set_initial_pose': ParameterValue(LaunchConfiguration('set_initial_pose'),
                                           value_type=bool),
        'initial_pose.x': ParameterValue(LaunchConfiguration('initial_x'), value_type=float),
        'initial_pose.y': ParameterValue(LaunchConfiguration('initial_y'), value_type=float),
        'initial_pose.yaw': ParameterValue(LaunchConfiguration('initial_yaw'),
                                           value_type=float),
        'scan_topic': 'scan_localization',
    }])
    bt_navigator = _nav2_node('nav2_bt_navigator', 'bt_navigator', common_parameters + [{
        # Keep valid routes and replan on blockage.
        'default_nav_to_pose_bt_xml': nav_to_pose_bt,
        'default_nav_through_poses_bt_xml': LaunchConfiguration('nav_through_poses_bt'),
    }])

    planar_velocity_limiter = Node(
        package='robot_navigation',
        executable='planar_velocity_limiter',
        name='planar_velocity_limiter',
        parameters=common_parameters,
        output='screen',
    )

    navigation_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        parameters=[
            {
                'autostart': ParameterValue(autostart, value_type=bool),
                'node_names': lifecycle_navigation,
                **sim_time_parameter,
            },
        ],
        output='screen',
    )

    arguments = navigation_arguments() + [
        DeclareLaunchArgument('swerve_rail', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rail_stroke', default_value='1.0'),
        DeclareLaunchArgument('rail_offset', default_value='0.0'),
        DeclareLaunchArgument(
            'controller_overrides', default_value='',
            description='Optional controller parameters applied after the planner profile.'),
        DeclareLaunchArgument(
            'slam', default_value='false', choices=['true', 'false'],
            description='Map while driving with slam_toolbox instead of map_server and AMCL.',
        ),
        DeclareLaunchArgument(
            'allow_unknown', default_value='false', choices=['true', 'false'],
            description='Let the Omni planner cross cells the map has never seen.',
        ),
        DeclareLaunchArgument(
            'map',
            description='Required: absolute path to the map YAML that matches the world.',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(
                navigation_share, 'config', 'nav2_flow_params.yaml'),
            description='Nav2 parameters for the holonomic FLOW base.',
        ),
        DeclareLaunchArgument(
            'nav_through_poses_bt',
            default_value=os.path.join(
                navigation_share, 'behavior_trees', 'navigate_through_poses_holonomic.xml'),
        ),
        DeclareLaunchArgument(
            'nav_to_pose_bt',
            default_value=os.path.join(
                navigation_share, 'behavior_trees', 'navigate_holonomic.xml'),
            description='Keep valid paths and replan on blockage; recover without spinning.',
        ),
        DeclareLaunchArgument('set_initial_pose', default_value='false'),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
    ]
    simulated_inputs = [
        OpaqueFunction(function=_drive, args=[sim_time_parameter, bool(simulation)]),
    ] + (simulation or []) + [
        GroupAction(
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('use_imu'), "'.lower() == 'true' or '",
                LaunchConfiguration('drive'), "' == 'swerve'"])),
            actions=[
                Node(package='robot_simulation', executable='inertial_measurements',
                     condition=IfCondition(EqualsSubstitution(LaunchConfiguration('drive'),
                                                              'mecanum')),
                     parameters=[sim_time_parameter], output='screen'),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(
                        get_package_share_directory('robot_state_estimation'),
                        'launch', 'state_estimation.launch.py')),
                    launch_arguments={'use_sim_time': use_sim_time}.items()),
            ]),
    ]
    localization = [] if live_grid else [
        OpaqueFunction(function=_localization, args=[
            sim_time_parameter, [map_server, localization_scan, amcl]]),
    ]
    sensors = simulated_inputs if inputs is None else inputs
    return arguments + sensors + localization + [
        OpaqueFunction(function=_navigation_servers, args=[common_parameters]),
        _nav2_node('nav2_smoother', 'smoother_server', common_parameters),
        _nav2_node('nav2_behaviors', 'behavior_server', common_parameters, remap_cmd_vel=True),
        bt_navigator,
        _nav2_node('nav2_waypoint_follower', 'waypoint_follower', common_parameters),
        _nav2_node('nav2_velocity_smoother', 'velocity_smoother', common_parameters,
                   remap_cmd_vel=True),
        planar_velocity_limiter,
        _nav2_node('nav2_collision_monitor', 'collision_monitor', common_parameters),
        navigation_manager,
    ]
