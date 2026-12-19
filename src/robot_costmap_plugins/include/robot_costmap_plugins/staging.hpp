// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#pragma once

#include <algorithm>
#include <cmath>
#include <vector>
#include "nav_msgs/msg/path.hpp"
#include "robot_costmap_plugins/height_map.hpp"
#include "tf2/utils.h"

namespace robot_costmap_plugins
{
inline void setYaw(geometry_msgs::msg::PoseStamped & pose, double yaw)
{
  pose.pose.orientation.x = 0.0;
  pose.pose.orientation.y = 0.0;
  pose.pose.orientation.z = std::sin(yaw / 2);
  pose.pose.orientation.w = std::cos(yaw / 2);
}

// Translate at a fixed heading from pose a to pose b with 5 mm steps.
inline bool slideClear(
  const HeightMap & heights_, const geometry_msgs::msg::Pose & a,
  const geometry_msgs::msg::Pose & b, double yaw)
{
  const double dx = b.position.x - a.position.x, dy = b.position.y - a.position.y;
  const int steps = std::max(1, int(std::ceil(std::hypot(dx, dy) / .005)));
  for (int k = 0; k <= steps; ++k) {
    const double f = double(k) / steps;
    if (heights_.blocked(a.position.x + f * dx, a.position.y + f * dy, yaw)) {return false;}
  }
  return true;
}

// Turn in place by the shortest angle, sampling every 5 mm of corner travel.
inline bool spinClear(const HeightMap & heights_, double x, double y, double yaw, double turn)
{
  const int steps = std::max(1, int(std::ceil(.55 * std::abs(turn) / .005)));
  for (int k = 0; k <= steps; ++k) {
    if (heights_.blocked(x, y, yaw + turn * double(k) / steps)) {return false;}
  }
  return true;
}

// Hold the start heading along the route, rotate to the goal heading at the
// first pose with room to turn, then keep the goal heading. Empty if no such
// pose exists or the route needs no turn. Caller holds the costmap lock.
inline nav_msgs::msg::Path stagedTurn(const HeightMap & heights_, const nav_msgs::msg::Path & route)
{
  const size_t n = route.poses.size();
  if (!heights_.active() || n < 2) {return nav_msgs::msg::Path{};}
  const double yaw0 = tf2::getYaw(route.poses.front().pose.orientation);
  const double yawg = tf2::getYaw(route.poses.back().pose.orientation);
  const double turn = std::remainder(yawg - yaw0, 2 * M_PI);
  if (!std::isfinite(turn) || std::abs(turn) < 1e-3) {return nav_msgs::msg::Path{};}
  const auto at = [&](size_t i) -> const geometry_msgs::msg::Pose & {return route.poses[i].pose;};
  std::vector<char> before(n, 0), after(n, 0);
  before[0] = !heights_.blocked(at(0).position.x, at(0).position.y, yaw0);
  for (size_t i = 1; i < n; ++i) {
    before[i] = before[i - 1] && slideClear(heights_, at(i - 1), at(i), yaw0);
  }
  after[n - 1] = !heights_.blocked(at(n - 1).position.x, at(n - 1).position.y, yawg);
  for (size_t i = n - 1; i-- > 0;) {
    after[i] = after[i + 1] && slideClear(heights_, at(i), at(i + 1), yawg);
  }
  for (size_t k = 0; k < n; ++k) {
    if (!before[k] || !after[k] ||
      !spinClear(heights_, at(k).position.x, at(k).position.y, yaw0, turn))
    {
      continue;
    }
    nav_msgs::msg::Path result;
    result.header = route.header;
    for (size_t i = 0; i < n; ++i) {
      auto pose = route.poses[i];
      setYaw(pose, i <= k ? yaw0 : yawg);
      result.poses.push_back(pose);
      if (i == k) {
        setYaw(pose, yawg);
        result.poses.push_back(pose);
      }
    }
    return result;
  }
  return nav_msgs::msg::Path{};
}
}  // namespace robot_costmap_plugins
