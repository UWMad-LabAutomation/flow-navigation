// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#pragma once

#include <cmath>
#include <mutex>
#include <vector>
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"

namespace robot_costmap_plugins
{
// Corners 0 -> 1 follow the lane. Corners 0 -> 3 point toward the pedestrian.
class PassingZone
{
  using Zone = geometry_msgs::msg::PolygonStamped;
public:
  using Points = std::vector<geometry_msgs::msg::Point32>;

  void listen(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    const rclcpp::CallbackGroup::SharedPtr & group = nullptr)
  {
    if (!node) {throw std::runtime_error("Missing node for passing zone");}
    clock_ = node->get_clock();
    rclcpp::SubscriptionOptions options;
    options.callback_group = group;
    subscription_ = node->create_subscription<Zone>(
      "/navigation/passing_zone", 1, [this](Zone::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> guard(mutex_);
        latest_ = msg;
      }, options);
  }

  void reset()
  {
    std::lock_guard<std::mutex> guard(mutex_);
    latest_.reset();
  }

  Points points(const std::string & frame, tf2_ros::Buffer & tf)
  {
    Zone::ConstSharedPtr msg;
    {
      std::lock_guard<std::mutex> guard(mutex_);
      msg = latest_;
    }
    if (!msg || msg->polygon.points.size() != 4) {return {};}
    const auto now = clock_->now();
    const double age = (now - rclcpp::Time(msg->header.stamp, now.get_clock_type())).seconds();
    if (age < -.05 || age > .5) {return {};}
    Points result;
    try {
      result = msg->header.frame_id == frame ? msg->polygon.points :
        tf.transform(*msg, frame).polygon.points;
    } catch (const tf2::TransformException &) {
      return {};
    }
    for (const auto & p : result) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y)) {return {};}
    }
    return result;
  }

private:
  std::mutex mutex_;
  Zone::ConstSharedPtr latest_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Subscription<Zone>::SharedPtr subscription_;
};
}  // namespace robot_costmap_plugins
