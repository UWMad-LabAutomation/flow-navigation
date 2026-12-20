#!/usr/bin/env python3
"""Start the FLOW simulation, holonomic Nav2, and RViz."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from robot_simulation.graphics_configuration import graphics_environment
from robot_simulation.sensor_configuration import (
    sensor_launch_arguments, sensor_launch_configurations,
)


def _navigation_servers(context, common_parameters, tf_remappings):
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

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        parameters=common_parameters + overrides,
        remappings=tf_remappings + [('cmd_vel', 'cmd_vel_nav')],
        output='screen',
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        parameters=common_parameters + overrides + lattice,
        remappings=tf_remappings,
        output='screen',
    )

    return [controller_server, planner_server]


def _localization(context, common_parameters, tf_remappings, map_nodes):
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
                common_parameters[1], {'use_lifecycle_manager': True},
            ],
            remappings=tf_remappings, output='screen',
        )]
    autostart = LaunchConfiguration('autostart').perform(context) == 'true'
    return map_nodes + [Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        parameters=[{'autostart': autostart, 'node_names': names},
                    common_parameters[1]],
        output='screen',
    )]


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

    tf_remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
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

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        parameters=[
            params_file,
            {
                'yaml_filename': map_file,
                'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            },
        ],
        remappings=tf_remappings,
        output='screen',
    )

    localization_scan = Node(
        package='robot_navigation',
        executable='localization_scan',
        name='localization_scan',
        parameters=common_parameters,
        output='screen',
    )

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        parameters=common_parameters + [{
            'set_initial_pose': ParameterValue(LaunchConfiguration('set_initial_pose'),
                                               value_type=bool),
            'initial_pose.x': ParameterValue(LaunchConfiguration('initial_x'), value_type=float),
            'initial_pose.y': ParameterValue(LaunchConfiguration('initial_y'), value_type=float),
            'initial_pose.yaw': ParameterValue(LaunchConfiguration('initial_yaw'),
                                               value_type=float),
            'scan_topic': 'scan_localization',
        }],
        remappings=tf_remappings,
        output='screen',
    )

    smoother_server = Node(
        package='nav2_smoother',
        executable='smoother_server',
        name='smoother_server',
        parameters=common_parameters,
        remappings=tf_remappings,
        output='screen',
    )

    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        parameters=common_parameters,
        remappings=tf_remappings + [('cmd_vel', 'cmd_vel_nav')],
        output='screen',
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        parameters=common_parameters + [{
            # Keep a valid route instead of choosing a new one every second.
            # This tree still checks for blockage and retains Nav2 recoveries.
            'default_nav_to_pose_bt_xml': nav_to_pose_bt,
            'default_nav_through_poses_bt_xml': LaunchConfiguration('nav_through_poses_bt'),
        }],
        remappings=tf_remappings,
        output='screen',
    )

    waypoint_follower = Node(
        package='nav2_waypoint_follower',
        executable='waypoint_follower',
        name='waypoint_follower',
        parameters=common_parameters,
        remappings=tf_remappings,
        output='screen',
    )

    velocity_smoother = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        name='velocity_smoother',
        parameters=common_parameters,
        remappings=tf_remappings + [('cmd_vel', 'cmd_vel_nav')],
        output='screen',
    )

    collision_monitor = Node(
        package='nav2_collision_monitor',
        executable='collision_monitor',
        name='collision_monitor',
        parameters=common_parameters,
        remappings=tf_remappings,
        output='screen',
    )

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
                'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            },
        ],
        output='screen',
    )

    rviz = Node(
        condition=IfCondition(use_rviz),
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        additional_env=graphics_environment(),
        parameters=[{
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
        }],
        output='screen',
    )

    return LaunchDescription(sensor_launch_arguments() + [
        DeclareLaunchArgument(
            'planner', default_value='hybrid', choices=['hybrid', 'omni'],
            description='Forward Hybrid A* or 5 cm Omni lattice with lateral path tracking.',
        ),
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
            'use_sim_time', default_value='true',
            description='Use Gazebo time.',
        ),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            description='Bring Nav2 lifecycle nodes to active automatically.',
        ),
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='Start RViz with the Nav2 display layout.',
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
            common_parameters, tf_remappings, [map_server, localization_scan, amcl]]),
        OpaqueFunction(function=_navigation_servers, args=[common_parameters, tf_remappings]),
        smoother_server,
        behavior_server,
        bt_navigator,
        waypoint_follower,
        velocity_smoother,
        planar_velocity_limiter,
        collision_monitor,
        navigation_manager,
        rviz,
    ])
