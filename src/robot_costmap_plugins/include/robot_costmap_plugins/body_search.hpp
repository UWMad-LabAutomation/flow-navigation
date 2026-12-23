// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <queue>
#include <unordered_map>
#include <utility>
#include <vector>
#include "nav_msgs/msg/path.hpp"
#include "robot_costmap_plugins/height_map.hpp"
#include "robot_costmap_plugins/staging.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace robot_costmap_plugins
{
struct BodyPose
{
  double x, y, yaw;
};

// Check a straight move with a simultaneous shortest turn, sampling every 5 mm
// of travel plus corner travel.
inline bool sweepClear(
  const HeightMap & heights, const BodyPose & a, const BodyPose & b, double margin)
{
  const double dx = b.x - a.x, dy = b.y - a.y;
  const double turn = std::remainder(b.yaw - a.yaw, 2 * M_PI);
  const int steps = std::max(
    1, int(std::ceil((std::hypot(dx, dy) + .55 * std::abs(turn)) / .005)));
  for (int k = 0; k <= steps; ++k) {
    const double f = double(k) / steps;
    if (heights.blocked(a.x + f * dx, a.y + f * dy, a.yaw + f * turn, nullptr, margin)) {
      return false;
    }
  }
  return true;
}

// A* over x, y and heading with the whole body checked at every move, so it can
// combine sideways slides and small turns. Holding the heading is preferred.
// Empty if no route is found. Caller holds the costmap lock.
inline std::vector<BodyPose> searchBody(
  const HeightMap & heights, const BodyPose & start, const BodyPose & goal, double margin,
  const std::function<bool()> & cancelled, size_t max_poses = 300000)
{
  constexpr double step = 0.025, dyaw = M_PI / 36, turn_cost = 0.05;
  constexpr int headings = 72;
  struct Node
  {
    int i, j, a;
    double cost;
    int64_t parent;
  };
  const auto key = [](int i, int j, int a) {
      return (int64_t(i + 100000) << 40) | (int64_t(j + 100000) << 16) | a;
    };
  const auto pose = [&](const Node & n) {
      return BodyPose{start.x + n.i * step, start.y + n.j * step, start.yaw + n.a * dyaw};
    };
  const auto estimate = [&](const BodyPose & p) {
      return std::hypot(p.x - goal.x, p.y - goal.y) +
             turn_cost * std::abs(std::remainder(goal.yaw - p.yaw, 2 * M_PI)) / dyaw;
    };
  std::unordered_map<int64_t, Node> seen;
  using Entry = std::pair<double, int64_t>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
  const int64_t first = key(0, 0, 0);
  seen[first] = {0, 0, 0, 0.0, first};
  open.push({estimate(start), first});
  size_t expanded = 0;
  while (!open.empty() && seen.size() < max_poses) {
    const auto [priority, id] = open.top();
    open.pop();
    const Node node = seen.at(id);
    const BodyPose here = pose(node);
    if (priority > node.cost + estimate(here) + 1e-9) {continue;}
    if (++expanded % 500 == 0 && cancelled()) {return {};}
    if (std::hypot(here.x - goal.x, here.y - goal.y) <= 2 * step &&
      sweepClear(heights, here, goal, margin))
    {
      std::vector<BodyPose> route{goal};
      for (int64_t k = id; ; k = seen.at(k).parent) {
        route.push_back(pose(seen.at(k)));
        if (k == first) {break;}
      }
      std::reverse(route.begin(), route.end());
      return route;
    }
    for (int move = 0; move < 10; ++move) {
      static constexpr int di[10] = {1, -1, 0, 0, 1, 1, -1, -1, 0, 0};
      static constexpr int dj[10] = {0, 0, 1, -1, 1, -1, 1, -1, 0, 0};
      static constexpr int da[10] = {0, 0, 0, 0, 0, 0, 0, 0, 1, -1};
      Node next{node.i + di[move], node.j + dj[move], (node.a + da[move] + headings) % headings,
        0.0, id};
      next.cost = node.cost +
        (da[move] ? turn_cost : step * std::hypot(di[move], dj[move]));
      const int64_t k = key(next.i, next.j, next.a);
      const auto found = seen.find(k);
      if (found != seen.end() && found->second.cost <= next.cost) {continue;}
      const BodyPose there = pose(next);
      if (!sweepClear(heights, here, there, margin)) {continue;}
      seen[k] = next;
      open.push({next.cost + estimate(there), k});
    }
  }
  return {};
}

// Search with spare clearance for tracking error first, then with none, giving
// each attempt a time limit. Grid steps are replaced by the longest clear
// straight moves. Caller holds the lock.
inline nav_msgs::msg::Path bodySearch(
  const HeightMap & heights, const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal, const std::function<bool()> & cancelled)
{
  if (!heights.active()) {return nav_msgs::msg::Path{};}
  const BodyPose a{start.pose.position.x, start.pose.position.y,
    tf2::getYaw(start.pose.orientation)};
  const BodyPose b{goal.pose.position.x, goal.pose.position.y,
    tf2::getYaw(goal.pose.orientation)};
  for (const double margin : {HeightMap::max_margin, 0.0}) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    const auto stop = [&] {return cancelled() || std::chrono::steady_clock::now() > deadline;};
    const auto route = searchBody(heights, a, b, margin, stop);
    if (route.empty()) {continue;}
    nav_msgs::msg::Path path;
    path.header = goal.header;
    path.poses.push_back(start);
    for (size_t i = 0; i + 1 < route.size(); ) {
      size_t next = route.size() - 1;
      while (next > i + 1 && !sweepClear(heights, route[i], route[next], margin)) {--next;}
      const double dx = route[next].x - route[i].x, dy = route[next].y - route[i].y;
      const double turn = std::remainder(route[next].yaw - route[i].yaw, 2 * M_PI);
      const int count = std::max(
        1, int(std::ceil(std::max(std::hypot(dx, dy) / .05, std::abs(turn) / (M_PI / 36)))));
      for (int k = 1; k <= count; ++k) {
        const double f = double(k) / count;
        auto pose = goal;
        pose.pose.position.x = route[i].x + f * dx;
        pose.pose.position.y = route[i].y + f * dy;
        setYaw(pose, route[i].yaw + f * turn);
        path.poses.push_back(pose);
      }
      i = next;
    }
    return path;
  }
  return nav_msgs::msg::Path{};
}
}  // namespace robot_costmap_plugins
