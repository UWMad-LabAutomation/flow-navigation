// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#pragma once

#include <algorithm>
#include <cmath>
#include <vector>
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace robot_costmap_plugins
{
// A candidate only. The lab planner must validate the entire swept motion.
inline nav_msgs::msg::Path holonomicApproach(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  const auto & a = start.pose.position;
  const auto & b = goal.pose.position;
  const double length = std::hypot(b.x - a.x, b.y - a.y);
  const double yaw = tf2::getYaw(start.pose.orientation);
  const double turn = std::remainder(tf2::getYaw(goal.pose.orientation) - yaw, 2 * M_PI);
  const int count = std::max(1, int(std::ceil(length / .05)));
  nav_msgs::msg::Path result;
  result.poses.push_back(start);
  for (int i = 1; i < count; ++i) {
    const double f = double(i) / count;
    auto p = goal;
    p.pose.position.x = a.x + f * (b.x - a.x);
    p.pose.position.y = a.y + f * (b.y - a.y);
    p.pose.orientation.z = std::sin((yaw + f * turn) / 2);
    p.pose.orientation.w = std::cos((yaw + f * turn) / 2);
    result.poses.push_back(p);
  }
  result.poses.push_back(goal);
  return result;
}

// Return an empty path to defer to the Omni lattice. Caller holds the costmap lock.
inline nav_msgs::msg::Path sidestep(
  const nav2_costmap_2d::Costmap2D & map,
  const std::vector<geometry_msgs::msg::Point> & footprint,
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  if (footprint.size() < 3) {return nav_msgs::msg::Path{};}
  const auto & a = start.pose.position;
  const auto & b = goal.pose.position;
  const double yaw = tf2::getYaw(goal.pose.orientation);
  const double dyaw = std::remainder(tf2::getYaw(start.pose.orientation) - yaw, 2 * M_PI);
  const double c = std::cos(yaw), s = std::sin(yaw);
  const double dx = b.x - a.x, dy = b.y - a.y;
  const double forward = dx * c + dy * s, lateral = dy * c - dx * s;
  const double res = map.getResolution();
  // Allow one cell of longitudinal pose error. Keep normal turns on the lattice.
  if (!std::isfinite(forward + lateral + dyaw) || std::abs(dyaw) > 0.05 ||
    std::abs(forward) > res || std::abs(lateral) < res)
  {
    return nav_msgs::msg::Path{};
  }

  // Bound the entire sweep in the goal frame, including the small initial yaw
  // correction. Check all interior cells too, including isolated scan marks.
  double left = 0, right = 0, front = 0, rear = 0, radius = 0;
  for (const auto & p : footprint) {
    left = std::max(left, p.y);
    right = std::min(right, p.y);
    front = std::max(front, p.x);
    rear = std::min(rear, p.x);
    radius = std::max(radius, std::hypot(p.x, p.y));
  }
  const double margin = radius * std::abs(dyaw);
  front += std::max(forward, 0.0) + margin;
  rear += std::min(forward, 0.0) - margin;
  left += std::max(lateral, 0.0) + margin;
  right += std::min(lateral, 0.0) - margin;
  unsigned int i0 = map.getSizeInCellsX(), j0 = map.getSizeInCellsY(), i1 = 0, j1 = 0;
  for (double u : {rear, front}) {
    for (double v : {right, left}) {
      unsigned int i, j;
      if (!map.worldToMap(a.x + u * c - v * s, a.y + u * s + v * c, i, j)) {return nav_msgs::msg::Path{};}
      i0 = std::min(i0, i);
      j0 = std::min(j0, j);
      i1 = std::max(i1, i);
      j1 = std::max(j1, j);
    }
  }
  const double half_cell = 0.5 * res * (std::abs(c) + std::abs(s));
  for (unsigned int j = j0; j <= j1; ++j) {
    for (unsigned int i = i0; i <= i1; ++i) {
      if (map.getCost(i, j) < nav2_costmap_2d::LETHAL_OBSTACLE) {continue;}
      double x, y;
      map.mapToWorld(i, j, x, y);
      const double u = (x - a.x) * c + (y - a.y) * s;
      const double v = (y - a.y) * c - (x - a.x) * s;
      if (u >= rear - half_cell && u <= front + half_cell &&
        v >= right - half_cell && v <= left + half_cell)
      {
        return nav_msgs::msg::Path{};
      }
    }
  }
  nav_msgs::msg::Path path;
  path.header = goal.header;
  const int count = std::ceil(std::hypot(dx, dy) / res);
  for (int k = 0; k <= count; ++k) {
    auto pose = goal;
    pose.pose.position.x = a.x + dx * k / count;
    pose.pose.position.y = a.y + dy * k / count;
    path.poses.push_back(pose);
  }
  return path;
}
}  // namespace robot_costmap_plugins
