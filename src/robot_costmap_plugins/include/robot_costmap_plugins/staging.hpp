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

// Signed angle from the start heading to the route's first tangent (taken
// `lookahead` metres ahead). NaN when the route is too short or has no tangent.
inline double travelAngle(const nav_msgs::msg::Path & route, double lookahead = 0.5)
{
  const size_t n = route.poses.size();
  if (n < 3) {return std::nan("");}
  const auto & a = route.poses.front().pose.position;
  size_t j = 1;
  while (j + 1 < n && std::hypot(route.poses[j].pose.position.x - a.x,
    route.poses[j].pose.position.y - a.y) < lookahead) {++j;}
  const double dx = route.poses[j].pose.position.x - a.x;
  const double dy = route.poses[j].pose.position.y - a.y;
  if (std::hypot(dx, dy) < 1e-6) {return std::nan("");}
  return std::remainder(std::atan2(dy, dx) - tf2::getYaw(route.poses.front().pose.orientation),
           2 * M_PI);
}

// Index of the first pose whose move from its predecessor sweeps the whole body into
// something (0 if the first pose itself is blocked), or the route size if all clear.
// Moves are sampled every 5 mm of travel plus corner travel, as the planner's check does.
inline size_t firstBlockedPose(
  const HeightMap & heights, const nav_msgs::msg::Path & route, double margin = 0.0)
{
  const size_t n = route.poses.size();
  for (size_t i = 0; i < n; ++i) {
    const auto & b = route.poses[i].pose;
    const double yb = tf2::getYaw(b.orientation);
    if (i == 0) {
      if (heights.blocked(b.position.x, b.position.y, yb, nullptr, margin)) {return 0;}
      continue;
    }
    const auto & a = route.poses[i - 1].pose;
    const double ya = tf2::getYaw(a.orientation);
    const double dx = b.position.x - a.position.x, dy = b.position.y - a.position.y;
    const double turn = std::remainder(yb - ya, 2 * M_PI);
    const int steps = std::max(1, int(std::ceil((std::hypot(dx, dy) + .55 * std::abs(turn)) / .005)));
    for (int k = 1; k <= steps; ++k) {
      const double f = double(k) / steps;
      if (heights.blocked(a.position.x + f * dx, a.position.y + f * dy, ya + f * turn, nullptr,
        margin))
      {
        return i;
      }
    }
  }
  return n;
}

// The depth camera sees +-45 degrees (90 degree horizontal field of view), so a
// route whose first leg is more than 30 degrees off the heading would be driven
// partly blind: turn first. After a turn for the same goal, 15 degrees keeps a
// replan made before the spin finishes from flipping back.
inline bool leavesCameraView(double angle, bool already_turned)
{
  const double limit = (already_turned ? 15.0 : 30.0) * M_PI / 180.0;
  return std::isfinite(angle) && std::abs(angle) > limit;
}

// First pose whose travel direction (the tangent `lookahead` metres ahead) leaves
// the camera's view, i.e. is more than `limit` radians off that pose's own heading.
// Poses within `tail` metres of the goal are ignored: the final approach turns to
// the goal heading on purpose. Returns the route size when every pose is in view.
inline size_t firstOffCameraView(
  const nav_msgs::msg::Path & route, double limit, double lookahead = 0.5, double tail = 0.3)
{
  const size_t n = route.poses.size();
  if (n < 3) {return n;}
  const auto at = [&](size_t i) -> const geometry_msgs::msg::Point & {
      return route.poses[i].pose.position;};
  std::vector<double> remaining(n, 0.0);  // path length from each pose to the goal
  for (size_t i = n - 1; i-- > 0;) {
    remaining[i] = remaining[i + 1] + std::hypot(at(i + 1).x - at(i).x, at(i + 1).y - at(i).y);
  }
  size_t j = 1;
  for (size_t i = 0; i + 1 < n; ++i) {
    if (remaining[i] <= tail) {break;}
    j = std::max(j, i + 1);
    while (j + 1 < n && std::hypot(at(j).x - at(i).x, at(j).y - at(i).y) < lookahead) {++j;}
    const double dx = at(j).x - at(i).x, dy = at(j).y - at(i).y;
    if (std::hypot(dx, dy) < 1e-6) {continue;}  // a spin in place
    const double off = std::remainder(
      std::atan2(dy, dx) - tf2::getYaw(route.poses[i].pose.orientation), 2 * M_PI);
    if (std::abs(off) > limit) {return i;}
  }
  return n;
}

// Like forwardHeadings, but no spin in place: from pose `from` the heading turns toward
// the travel direction while the base drives, at most `rate` radians per metre, then
// follows it. Poses before `from` keep their own headings, and the base ends with a spin
// to the goal heading. Slower to face the way it drives than a spin, so the caller uses it
// only where no spin has room. Empty if the route is too short or has no usable tangent.
inline nav_msgs::msg::Path gradualHeadings(
  const nav_msgs::msg::Path & route, size_t from, double rate = 2.0, double lookahead = 0.5)
{
  const size_t n = route.poses.size();
  if (n < 3 || from + 1 >= n || !(rate > 0.0)) {return nav_msgs::msg::Path{};}
  const auto at = [&](size_t i) -> const geometry_msgs::msg::Point & {
      return route.poses[i].pose.position;};
  nav_msgs::msg::Path result = route;
  double heading = tf2::getYaw(route.poses[from].pose.orientation);
  size_t j = from + 1;
  for (size_t i = from; i + 1 < n; ++i) {
    j = std::max(j, i + 1);
    while (j + 1 < n && std::hypot(at(j).x - at(i).x, at(j).y - at(i).y) < lookahead) {++j;}
    const double dx = at(j).x - at(i).x, dy = at(j).y - at(i).y;
    if (std::hypot(dx, dy) < 1e-6) {return nav_msgs::msg::Path{};}
    if (i > from) {
      const double ds = std::hypot(at(i).x - at(i - 1).x, at(i).y - at(i - 1).y);
      const double want = std::remainder(std::atan2(dy, dx) - heading, 2 * M_PI);
      heading += std::clamp(want, -rate * ds, rate * ds);
    }
    setYaw(result.poses[i], heading);
  }
  result.poses.push_back(route.poses.back());  // the final spin to the goal heading
  setYaw(result.poses[n - 1], heading);
  return result;
}

// Re-head a route so the base faces its direction of travel. The start heading
// is held until pose `spin_at` (or, with hold_start false, the route's own headings are
// kept up to it), where the base spins in place to the path
// tangent (taken `lookahead` metres ahead, so corners are smoothed); it then
// follows the tangent and spins to the goal heading at the last position. Empty
// when the route is shorter than min_length or has no usable tangent. The caller
// must validate the whole swept body before using the result.
inline nav_msgs::msg::Path forwardHeadings(
  const nav_msgs::msg::Path & route, size_t spin_at = 0, double lookahead = 0.5,
  double min_length = 1.0, bool hold_start = true, int spin_side = 0)
{
  const size_t n = route.poses.size();
  if (n < 3 || spin_at + 1 >= n) {return nav_msgs::msg::Path{};}
  const auto at = [&](size_t i) -> const geometry_msgs::msg::Point & {
      return route.poses[i].pose.position;};
  double length = 0.0;
  for (size_t i = 1; i < n; ++i) {
    length += std::hypot(at(i).x - at(i - 1).x, at(i).y - at(i - 1).y);
  }
  if (!(length >= min_length)) {return nav_msgs::msg::Path{};}
  std::vector<double> heading(n);
  double last = 0.0;
  size_t j = 1;
  for (size_t i = 0; i + 1 < n; ++i) {
    j = std::max(j, i + 1);
    while (j + 1 < n && std::hypot(at(j).x - at(i).x, at(j).y - at(i).y) < lookahead) {++j;}
    const double dx = at(j).x - at(i).x, dy = at(j).y - at(i).y;
    if (std::hypot(dx, dy) < 1e-6) {return nav_msgs::msg::Path{};}
    heading[i] = last = std::atan2(dy, dx);
  }
  heading[n - 1] = last;
  const double yaw0 = tf2::getYaw(route.poses.front().pose.orientation);
  nav_msgs::msg::Path result;
  result.header = route.header;
  for (size_t i = 0; i < n; ++i) {
    auto pose = route.poses[i];
    if (i <= spin_at) {
      // Hold the start heading (the start leg is the bad one), or keep the route's
      // own headings up to the spin when only a later leg leaves the camera's view.
      if (hold_start) {setYaw(pose, yaw0);}
      result.poses.push_back(pose);
    }
    if (i >= spin_at) {
      // A half turn is ambiguous: the sweep (and the controller) may go either way
      // round, and an asymmetric body can clip one way and clear the other. With
      // spin_side +1 / -1, a mid pose fixes it counter-clockwise / clockwise.
      if (i == spin_at && spin_side != 0) {
        const double before = hold_start ? yaw0 : tf2::getYaw(route.poses[i].pose.orientation);
        const double delta = std::remainder(heading[i] - before, 2 * M_PI);
        if (std::abs(delta) > 2.0) {
          const double ccw = delta >= 0.0 ? delta : delta + 2 * M_PI;
          const double amount = spin_side > 0 ? ccw : ccw - 2 * M_PI;
          auto mid = pose;
          setYaw(mid, before + 0.5 * amount);
          result.poses.push_back(mid);
        }
      }
      setYaw(pose, heading[i]);
      result.poses.push_back(pose);
    }
  }
  result.poses.push_back(route.poses.back());
  return result;
}
// Speeds the time estimate assumes, m/s and rad/s. Axis limits are independent (the base
// is holonomic), so a segment takes as long as its slowest axis. Reverse and sideways
// speeds are the slow ones the lab allows outside doors and the mill, so a route that
// backs up or slides scores badly. These are planning estimates, not measured hardware.
struct TimeModel
{
  double forward{0.40}, reverse{0.05}, lateral{0.05}, yaw{1.2};
};

// Estimated seconds to drive a route: per segment the slowest of the forward/reverse,
// sideways and turning times, measured in the pose's own heading frame.
inline double estimateSeconds(const nav_msgs::msg::Path & route, const TimeModel & m)
{
  double total = 0.0;
  for (size_t i = 1; i < route.poses.size(); ++i) {
    const auto & a = route.poses[i - 1].pose;
    const auto & b = route.poses[i].pose;
    const double dx = b.position.x - a.position.x, dy = b.position.y - a.position.y;
    const double ya = tf2::getYaw(a.orientation);
    const double along = dx * std::cos(ya) + dy * std::sin(ya);
    const double side = -dx * std::sin(ya) + dy * std::cos(ya);
    const double turn = std::abs(std::remainder(tf2::getYaw(b.orientation) - ya, 2 * M_PI));
    total += std::max({std::abs(along) / (along >= 0.0 ? m.forward : m.reverse),
        std::abs(side) / m.lateral, turn / m.yaw});
  }
  return total;
}

// A route that first drives `distance` metres straight ahead along the start heading
// (where the camera sees), so a spin can happen at that pose instead of at the start or
// by backing up. The route then rejoins the original from its second pose. Empty if the
// route is too short or the distance is not positive.
inline nav_msgs::msg::Path withForwardNudge(const nav_msgs::msg::Path & route, double distance)
{
  if (route.poses.size() < 3 || !(distance > 0.0)) {return nav_msgs::msg::Path{};}
  nav_msgs::msg::Path result = route;
  result.poses.clear();
  result.poses.push_back(route.poses.front());
  auto nudge = route.poses.front();
  const double yaw = tf2::getYaw(nudge.pose.orientation);
  nudge.pose.position.x += distance * std::cos(yaw);
  nudge.pose.position.y += distance * std::sin(yaw);
  result.poses.push_back(nudge);
  result.poses.insert(result.poses.end(), route.poses.begin() + 1, route.poses.end());
  return result;
}
}  // namespace robot_costmap_plugins
