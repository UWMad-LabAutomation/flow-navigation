#!/usr/bin/env python3
"""Start the FLOW simulation, holonomic Nav2, and RViz."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from robot_navigation.launch_arguments import navigation_arguments
from robot_simulation.graphics_configuration import graphics_environment, is_software_gl
from robot_simulation.sensor_configuration import (
    sensor_launch_arguments, sensor_launch_configurations,
)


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
    if slam:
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


def _rviz(context, rviz_config, sim_time_parameter):
    """Launch RViz with graphics overrides resolved from the active launch environment."""
    graphics = graphics_environment(context.environment)
    effective_env = {**context.environment, **graphics}
    actions = []
    if graphics:
        actions.append(LogInfo(msg=(
            'FLOW WSLg RViz graphics: requesting Mesa D3D12 ('
            + ', '.join(f'{k}={v}' for k, v in sorted(graphics.items())) + ')')))
    elif is_software_gl(effective_env):
        actions.append(LogInfo(msg='FLOW RViz graphics: software OpenGL override active'))
    actions.append(Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        additional_env=graphics,
        parameters=[sim_time_parameter],
        output='screen',
    ))
    return actions


def generate_launch_description():
    """Return a complete map-based navigation launch description."""
    navigation_share = get_package_share_directory('robot_navigation')
    simulation_share = get_package_share_directory('robot_simulation')

    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    nav_to_pose_bt = LaunchConfiguration('nav_to_pose_bt')
    world_file = LaunchConfiguration('world')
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

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                simulation_share, 'launch', 'flow_base_sim.launch.py')),
        launch_arguments={
            'world': world_file, **sensor_launch_configurations(),
            'gz_gui_config': LaunchConfiguration('gz_gui_config'),
        }.items(),
    )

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

    rviz = GroupAction(
        condition=IfCondition(use_rviz),
        actions=[OpaqueFunction(function=_rviz, args=[rviz_config, sim_time_parameter])],
    )

    return LaunchDescription(sensor_launch_arguments() + navigation_arguments() + [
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
            'world',
            default_value=os.path.join(
                simulation_share, 'worlds', 'flow_base.sdf'),
            description='SDF world file to load in Gazebo.',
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
        DeclareLaunchArgument(
            'rviz_config',
            default_value=os.path.join(
                navigation_share, 'config', 'flow_navigation.rviz'),
            description='RViz configuration file.',
        ),
        DeclareLaunchArgument('set_initial_pose', default_value='false'),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        DeclareLaunchArgument('gz_gui_config', default_value=''),
        simulation,
        OpaqueFunction(function=_localization, args=[
            sim_time_parameter, [map_server, localization_scan, amcl]]),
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
        rviz,
    ])
