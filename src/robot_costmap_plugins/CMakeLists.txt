# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.
cmake_minimum_required(VERSION 3.16)
project(robot_costmap_plugins)
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_mppi_controller REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(observed_obstacle_layer SHARED src/observed_obstacle_layer.cpp src/passing_layer.cpp)
target_compile_options(observed_obstacle_layer PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(observed_obstacle_layer PUBLIC nav2_costmap_2d::layers)
ament_target_dependencies(observed_obstacle_layer PUBLIC
  geometry_msgs pluginlib sensor_msgs tf2_geometry_msgs tf2_ros)
pluginlib_export_plugin_description_file(nav2_costmap_2d layers.xml)

add_library(omni_planner SHARED src/omni_planner.cpp)
target_compile_options(omni_planner PRIVATE $<$<NOT:$<CONFIG:Debug>>:-O3>)
ament_target_dependencies(omni_planner PUBLIC
  geometry_msgs nav2_core nav2_costmap_2d nav_msgs pluginlib rclcpp rclcpp_lifecycle
  sensor_msgs tf2 tf2_geometry_msgs tf2_ros)
pluginlib_export_plugin_description_file(nav2_core planners.xml)

add_library(height_critic SHARED src/height_critic.cpp src/passing_critic.cpp)
target_compile_options(height_critic PRIVATE $<$<NOT:$<CONFIG:Debug>>:-O3>)
ament_target_dependencies(height_critic
  geometry_msgs nav2_mppi_controller nav2_costmap_2d pluginlib rclcpp rclcpp_lifecycle
  sensor_msgs tf2_geometry_msgs tf2_ros)
pluginlib_export_plugin_description_file(nav2_mppi_controller critics.xml)

set(plugins observed_obstacle_layer omni_planner height_critic)
foreach(plugin IN LISTS plugins)
  target_include_directories(${plugin} PUBLIC include)
  target_compile_features(${plugin} PUBLIC cxx_std_17)
endforeach()
install(TARGETS ${plugins} LIBRARY DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_observed_layer test/test_observed_layer.cpp)
  target_link_libraries(test_observed_layer observed_obstacle_layer)
  foreach(test IN ITEMS test_height_map test_sidestep test_body_search)
    ament_add_gtest(${test} test/${test}.cpp)
    target_link_libraries(${test} omni_planner)
  endforeach()
endif()
ament_package()
