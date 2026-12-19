# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.
cmake_minimum_required(VERSION 3.16)
project(robot_rail_interfaces)
find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RailState.msg"
  "msg/RobotMode.msg"
  "action/MoveRail.action"
  "action/DockAndPrepare.action"
  "srv/Handoff.srv"
  DEPENDENCIES builtin_interfaces std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
