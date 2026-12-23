# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Shared defaults for the generated maze and supplied-world navigation launches."""

from launch.actions import DeclareLaunchArgument


def drive_arguments(default_drive='mecanum'):
    """Select drive and map localization independently in the lab and maze."""
    return [
        DeclareLaunchArgument('drive', default_value=default_drive, choices=['mecanum', 'swerve']),
        DeclareLaunchArgument('swerve_profile', default_value='shipped_launch',
                              choices=['shipped_launch', 'class_defaults']),
        DeclareLaunchArgument('localization', default_value='amcl', choices=['amcl', 'external']),
    ]


def navigation_arguments():
    """Create fresh launch actions for each navigation entry point."""
    return drive_arguments() + [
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
