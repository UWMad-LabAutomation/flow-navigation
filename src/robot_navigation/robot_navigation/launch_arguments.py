# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Shared defaults for the generated maze and supplied-world navigation launches."""

from launch.actions import DeclareLaunchArgument


def navigation_arguments():
    """Create fresh launch actions for each navigation entry point."""
    return [
        DeclareLaunchArgument(
            'planner', default_value='hybrid', choices=['hybrid', 'omni'],
            description='Forward Hybrid A* or 5 cm Omni lattice with lateral path tracking.',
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
    ]
