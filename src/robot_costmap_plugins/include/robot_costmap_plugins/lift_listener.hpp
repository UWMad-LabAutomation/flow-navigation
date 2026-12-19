// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#pragma once

#include <memory>
#include <string>
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "robot_costmap_plugins/height_map.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace robot_costmap_plugins
{
// Feeds the vertical rail joint position (metres from the exported travel
// pose) from /joint_states into a HeightMap. The map must outlive the listener.
class LiftListener
{
public:
  void attach(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, HeightMap * map,
    const std::string & joint = "linear_rail")
  {
    sub_ = node->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::QoS(10),
      [map, joint](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
        for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
          if (msg->name[i] == joint) {map->setLift(msg->position[i]);}
        }
      });
  }
  void detach() {sub_.reset();}

private:
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
};
}  // namespace robot_costmap_plugins
