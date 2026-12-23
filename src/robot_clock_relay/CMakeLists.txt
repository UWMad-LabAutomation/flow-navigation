# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.
cmake_minimum_required(VERSION 3.16)
project(robot_clock_relay)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)

add_executable(clock_relay src/clock_relay.cpp)
target_compile_options(clock_relay PRIVATE -Wall -Wextra -Wpedantic
  $<$<NOT:$<CONFIG:Debug>>:-O2>)
target_include_directories(clock_relay PRIVATE include)
ament_target_dependencies(clock_relay rclcpp rosgraph_msgs)
install(TARGETS clock_relay DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_throttle test/test_throttle.cpp)
  target_include_directories(test_throttle PRIVATE include)
endif()
ament_package()
