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

from robot_navigation.navigation_core import navigation_core
from robot_simulation.graphics_configuration import graphics_environment, is_software_gl
from robot_simulation.sensor_configuration import (
    sensor_launch_arguments, sensor_launch_configurations,
)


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
    """Start simulation, the shared navigation pipeline and optional RViz."""
    nav = get_package_share_directory('robot_navigation')
    sim = get_package_share_directory('robot_simulation')
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim, 'launch', 'flow_base_sim.launch.py')),
        launch_arguments={
            **sensor_launch_configurations(), 'world': LaunchConfiguration('world'),
            'gz_gui_config': LaunchConfiguration('gz_gui_config'),
            'drive': LaunchConfiguration('drive'), 'start_estimation': 'false',
        }.items(),
    )
    sim_time = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                               value_type=bool)}
    rviz = GroupAction(
        condition=IfCondition(LaunchConfiguration('use_rviz')),
        actions=[OpaqueFunction(function=_rviz, args=[LaunchConfiguration('rviz_config'),
                                                      sim_time])],
    )
    return LaunchDescription(sensor_launch_arguments() + [
        DeclareLaunchArgument('world', default_value=os.path.join(sim, 'worlds', 'flow_base.sdf')),
        DeclareLaunchArgument('gz_gui_config', default_value=''),
        DeclareLaunchArgument('rviz_config',
                              default_value=os.path.join(nav, 'config', 'flow_navigation.rviz')),
    ] + navigation_core([simulation]) + [rviz])
