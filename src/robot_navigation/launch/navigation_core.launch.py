# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Start the navigation pipeline without Gazebo or RViz."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from robot_navigation.navigation_core import navigation_core


def generate_launch_description():
    """Accept sensor topics from a separately started simulator or test fixture."""
    return LaunchDescription([DeclareLaunchArgument('use_imu', default_value='true')]
                             + navigation_core())
