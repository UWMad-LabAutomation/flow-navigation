// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include "nav2_core/global_planner.hpp"
#include "nav2_core/planner_exceptions.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "pluginlib/class_loader.hpp"
#include "robot_costmap_plugins/body_search.hpp"
#include "robot_costmap_plugins/sidestep.hpp"
#include "robot_costmap_plugins/height_map.hpp"
#include "robot_costmap_plugins/lift_listener.hpp"
#include "robot_costmap_plugins/staging.hpp"

namespace robot_costmap_plugins
{
class OmniPlanner : public nav2_core::GlobalPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map) override
  {
    map_ = map;
    auto node = parent.lock();
    const auto param = name + ".height_file";
    if (!node->has_parameter(param)) {node->declare_parameter(param, std::string(""));}
    heights_.load(node->get_parameter(param).as_string());
    // Face the travel direction on long transits instead of sliding backward.
    const auto forward = name + ".prefer_forward";
    if (!node->has_parameter(forward)) {node->declare_parameter(forward, true);}
    prefer_forward_ = node->get_parameter(forward).as_bool();
    const auto declare = [&](const std::string & key, double value) {
        const auto full = name + "." + key;
        if (!node->has_parameter(full)) {node->declare_parameter(full, value);}
        return node->get_parameter(full).as_double();
      };
    // Planning estimates for route time (not measured hardware): reverse and sideways are
    // the slow speeds the lab allows outside doors and the mill. nudge_max_m is how far the
    // base may first drive straight ahead to get room to spin; 0 turns that option off.
    time_.forward = declare("time_forward_speed", time_.forward);
    time_.reverse = declare("time_reverse_speed", time_.reverse);
    time_.lateral = declare("time_lateral_speed", time_.lateral);
    time_.yaw = declare("time_yaw_rate", time_.yaw);
    nudge_max_ = declare("forward_nudge_max_m", nudge_max_);
    lift_.attach(node, &heights_);
    clock_ = node->get_clock();
    logger_ = node->get_logger();
    lattice_ = loader_.createSharedInstance("nav2_smac_planner::SmacPlannerLattice");
    lattice_->configure(parent, name, tf, map);
  }

  void activate() override {lattice_->activate();}
  void deactivate() override {lattice_->deactivate();}
  void cleanup() override
  {
    lift_.detach();
    lattice_->cleanup();
    lattice_.reset();
    map_.reset();
  }

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancel_checker) override
  {
    auto * grid = map_->getCostmap();
    {
      std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
      if (std::abs(grid->getResolution() - 0.05) > 1e-6) {
        throw nav2_core::PlannerException("Omni lattice requires a 5 cm costmap");
      }
      if (cancel_checker()) {throw nav2_core::PlannerCancelled("Planning cancelled");}
      if (heights_.active()) {
        heights_.refresh(*grid);
        const auto & g = goal.pose.position;
        const double length = std::hypot(g.x - start.pose.position.x, g.y - start.pose.position.y);
        std::string reason;
        const double yaw = tf2::getYaw(goal.pose.orientation);
        if (heights_.blocked(g.x, g.y, yaw, &reason)) {
          throw nav2_core::PlannerException(
                  "Goal " + reason + " at yaw=" + std::to_string(yaw) + " rad");
        }
        if (length <= .08) {
          nav_msgs::msg::Path turn;
          turn.poses = {start, goal};
          return checked(turn);
        }
        // Use the base's independent yaw and translation for short approaches.
        // A blocked sweep must still get a chance to detour via the lattice.
        if (length <= 1.0) {
          auto line = holonomicApproach(start, goal);
          auto direct = checked(line, true);
          if (!direct.poses.empty()) {return direct;}
          // The blended turn clips something. Keep the heading and rotate
          // only where the body has room.
          auto held = stagedTurn(heights_, line);
          if (!held.poses.empty()) {
            direct = checked(held, true);
            if (!direct.poses.empty()) {return direct;}
          }
        }
      }
      auto path = sidestep(*grid, map_->getRobotFootprint(), start, goal);
      if (!path.poses.empty()) {
        auto direct = checked(path, true);
        if (!direct.poses.empty()) {return direct;}
      }
    }
    try {
      return preferForward(latticePlan(start, goal, cancel_checker), goal);
    } catch (const nav2_core::PlannerCancelled &) {
      throw;
    } catch (const nav2_core::PlannerException &) {
      if (!heights_.active()) {throw;}
      // Last resort: search again with the whole body checked at every move.
      std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
      heights_.refresh(*grid);
      auto around = bodySearch(heights_, start, goal, cancel_checker);
      if (cancel_checker()) {throw nav2_core::PlannerCancelled("Planning cancelled");}
      if (!around.poses.empty()) {
        around = checked(around, true);
        if (!around.poses.empty()) {
          RCLCPP_INFO(logger_, "Using the full-body fallback route (%zu poses)", around.poses.size());
          return preferForward(around, goal);
        }
      }
      throw;
    }
  }

private:
  bool prefer_forward_{true}, turned_{false};
  TimeModel time_;
  double nudge_max_{0.25};
  double goal_x_{1e9}, goal_y_{1e9};
  HeightMap heights_;
  LiftListener lift_;

  // Turn before a long transit whose first leg leaves the camera's view (more
  // than 30 degrees off the heading: the depth camera sees +-45 degrees).
  // Minimize blind travel. This includes goals behind the base
  // and sideways slides. The spin happens at the start, or at the first clear
  // pose along the route. The forward-facing route is used only if the whole
  // body clears; otherwise the lattice route is kept as planned.
  nav_msgs::msg::Path preferForward(
    nav_msgs::msg::Path path, const geometry_msgs::msg::PoseStamped & goal)
  {
    if (!prefer_forward_ || !heights_.active()) {return path;}
    const auto & g = goal.pose.position;
    if (std::hypot(g.x - goal_x_, g.y - goal_y_) > 0.1) {turned_ = false;}
    goal_x_ = g.x;
    goal_y_ = g.y;
    const double angle = travelAngle(path);
    const double limit = (turned_ ? 15.0 : 30.0) * M_PI / 180.0;
    const bool bad_start = leavesCameraView(angle, turned_);
    // A route can start in view and later slide sideways with the lattice's own
    // heading, so the whole route is checked, not only its first leg.
    const size_t off = firstOffCameraView(path, limit);
    if (!bad_start && off >= path.poses.size()) {
      report(path, "already facing the route");
      return path;
    }
    // Spin at the start for a bad start leg (holding the start heading until the
    // spin). For a later bad leg, spin where that leg begins, and if that clips,
    // earlier along the route where the heading is still fine. A clear spin at the first
    // spot cannot be beaten. Otherwise every clear option is timed and the fastest wins:
    // spinning further along the route (which may mean backing up blind at the slow
    // reverse speed) against first driving a short way straight ahead, where the camera
    // sees, and spinning there.
    nav_msgs::msg::Path best;
    double best_seconds = 1e18;
    std::string best_label;
    const auto consider = [&](nav_msgs::msg::Path candidate, const std::string & label) {
        const double seconds = estimateSeconds(candidate, time_);
        if (seconds < best_seconds) {
          best = std::move(candidate);
          best_seconds = seconds;
          best_label = label;
        }
      };
    // At a doorway the normal lookahead can swing a folded arm into the
    // jamb before clearing it. Delay the turn and check the full sweep again.
    const auto spin = [&](const nav_msgs::msg::Path & route, size_t at) {
        for (const double ahead : {0.5, 0.25, 0.15}) {
          for (const int side : {0, 1, -1}) {
            auto facing = forwardHeadings(route, at, ahead, 1.0, bad_start, side);
            if (facing.poses.empty()) {break;}
            auto verified = checked(std::move(facing), true);
            if (!verified.poses.empty()) {return verified;}
          }
        }
        return nav_msgs::msg::Path{};
      };
    size_t spin_at = bad_start ? 0 : off;
    for (int attempt = 0; attempt < 6; ++attempt) {
      auto verified = spin(path, spin_at);
      if (!verified.poses.empty()) {
        if (attempt == 0) {
          turned_ = true;
          report(verified, "turn to face route");
          return verified;
        }
        consider(std::move(verified), "spin " + std::to_string(spin_at) + " poses along the route");
        break;
      }
      // First try a small nudge out of a corner, before backing half a metre.
      double travelled = 0.0;
      size_t next = spin_at;
      if (bad_start) {
        while (next + 2 < path.poses.size() && travelled < (attempt < 2 ? 0.15 : 0.5)) {
          const auto & a = path.poses[next].pose.position;
          const auto & b = path.poses[next + 1].pose.position;
          travelled += std::hypot(b.x - a.x, b.y - a.y);
          ++next;
        }
      } else {
        while (next > 0 && travelled < 0.5) {
          const auto & a = path.poses[next].pose.position;
          const auto & b = path.poses[next - 1].pose.position;
          travelled += std::hypot(b.x - a.x, b.y - a.y);
          --next;
        }
      }
      if (next == spin_at) {break;}
      spin_at = next;
    }
    // Drive straight ahead a little, then spin there and rejoin the route. The nearest
    // distance that clears is the fastest, so the first one found is enough.
    if (bad_start && nudge_max_ > 0.0) {
      for (const double distance : {0.10, 0.15, 0.20, 0.25}) {
        if (distance > nudge_max_ + 1e-9) {break;}
        const auto nudged = withForwardNudge(path, distance);
        auto verified = spin(nudged, 1);
        if (!verified.poses.empty()) {
          char label[64];
          std::snprintf(label, sizeof(label), "drive ahead %.2f m, then spin", distance);
          consider(std::move(verified), label);
          break;
        }
      }
    }
    if (!best.poses.empty()) {
      turned_ = true;
      report(best, best_label);
      return best;
    }
    // No spin has room. Turning while driving still beats driving sideways, so turn
    // gradually from where the route first leaves the camera's view.
    {
      auto gradual = gradualHeadings(path, bad_start ? 0 : off);
      if (!gradual.poses.empty()) {
        gradual = checked(gradual, true);
        if (!gradual.poses.empty()) {
          RCLCPP_INFO(logger_, "No clear spot to spin; turning gradually toward the route");
          turned_ = true;
          report(gradual, "turn while driving");
          return gradual;
        }
      }
    }
    RCLCPP_WARN(
      logger_, "No clear spot to turn toward the route; driving the lattice headings (camera "
      "view not guaranteed)");
    report(path, "lattice headings");
    return path;
  }

  void report(const nav_msgs::msg::Path & route, const std::string & how)
  {
    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 2000, "Estimated travel time %.1f s over %zu poses (%s)",
      estimateSeconds(route, time_), route.poses.size(), how.c_str());
  }

  // Pose index at least `distance` metres from `from` along the route (before it when
  // `step` is -1), moved on until the body has room, so a local search can start and end
  // on poses that are themselves free.
  size_t freePoseAround(const nav_msgs::msg::Path & path, size_t from, int step, double distance)
  {
    const int last = int(path.poses.size()) - 1;
    int i = int(from);
    double travelled = 0.0;
    while (i + step >= 0 && i + step <= last && travelled < distance) {
      const auto & a = path.poses[i].pose.position;
      const auto & b = path.poses[i + step].pose.position;
      travelled += std::hypot(b.x - a.x, b.y - a.y);
      i += step;
    }
    while (i + step >= 0 && i + step <= last) {
      const auto & p = path.poses[i].pose;
      if (!heights_.blocked(
          p.position.x, p.position.y, tf2::getYaw(p.orientation), nullptr, HeightMap::max_margin))
      {
        break;
      }
      i += step;
    }
    return size_t(i);
  }

  // The lattice only knows the small flat footprint, so its route can clip the full body
  // at a door. Instead of searching the whole trip with the (slow) full-body search, search
  // only a stretch around each blocked spot, splice it in, and check the whole route again.
  // Empty if a stretch has no route or blocked spots remain after a few repairs.
  nav_msgs::msg::Path repairLocally(
    nav_msgs::msg::Path path, const std::function<bool()> & cancel_checker)
  {
    for (int round = 0; round < 4; ++round) {
      const size_t blocked = firstBlockedPose(heights_, path);
      if (blocked >= path.poses.size()) {return path;}
      const size_t a = freePoseAround(path, blocked, -1, 1.5);
      const size_t b = freePoseAround(path, blocked, +1, 1.5);
      if (a >= b) {return nav_msgs::msg::Path{};}
      const auto local = bodySearch(heights_, path.poses[a], path.poses[b], cancel_checker);
      if (cancel_checker()) {throw nav2_core::PlannerCancelled("Planning cancelled");}
      if (local.poses.empty()) {return nav_msgs::msg::Path{};}
      nav_msgs::msg::Path joined;
      joined.header = path.header;
      joined.poses.assign(path.poses.begin(), path.poses.begin() + a);
      joined.poses.insert(joined.poses.end(), local.poses.begin(), local.poses.end());
      joined.poses.insert(joined.poses.end(), path.poses.begin() + b + 1, path.poses.end());
      RCLCPP_INFO(
        logger_, "Repaired the blocked stretch between poses %zu and %zu with a full-body search",
        a, b);
      path = std::move(joined);
    }
    return firstBlockedPose(heights_, path) >= path.poses.size() ? path : nav_msgs::msg::Path{};
  }

  nav_msgs::msg::Path latticePlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    const std::function<bool()> & cancel_checker)
  {
    auto * grid = map_->getCostmap();
    auto path = lattice_->createPlan(start, goal, cancel_checker);
    if (!heights_.active() || path.poses.empty()) {return path;}
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
    heights_.refresh(*grid);
    path.poses.insert(path.poses.begin(), start);
    try {
      return checked(path);
    } catch (const nav2_core::PlannerException &) {
      // The lattice only knew the small flat footprint, so its turns can sweep
      // the full body into a tight gap. Retry with the heading held.
      auto held = stagedTurn(heights_, path);
      if (!held.poses.empty()) {
        auto retry = checked(held, true);
        if (!retry.poses.empty()) {return retry;}
      }
      auto repaired = repairLocally(path, cancel_checker);
      if (!repaired.poses.empty()) {
        // Never return a route the whole-body check has not passed.
        auto verified = checked(repaired, true);
        if (!verified.poses.empty()) {return verified;}
      }
      throw;
    }
  }

  nav_msgs::msg::Path checked(nav_msgs::msg::Path path, bool allow_detour = false)
  {
    path.header = path.poses.back().header;
    path.header.stamp = clock_->now();
    for (auto & p : path.poses) {p.header = path.header;}
    if (!heights_.active()) {return path;}
    std::string reason;
    for (size_t i = 1; i < path.poses.size(); ++i) {
      const auto & a = path.poses[i - 1].pose;
      const auto & b = path.poses[i].pose;
      const double dx = b.position.x - a.position.x, dy = b.position.y - a.position.y;
      const double yaw = tf2::getYaw(a.orientation);
      const double angle = std::remainder(tf2::getYaw(b.orientation) - yaw, 2 * M_PI);
      const int steps = std::max(1, int(std::ceil((std::hypot(dx, dy) + .55 * std::abs(angle)) / .005)));
      for (int k = 0; k <= steps; ++k) {
        const double f = double(k) / steps;
        const double x = a.position.x + f * dx, y = a.position.y + f * dy;
        const double heading = yaw + f * angle;
        if (heights_.blocked(x, y, heading, &reason)) {
          if (allow_detour) {return nav_msgs::msg::Path{};}
          throw nav2_core::PlannerException(
                  reason + " at x=" + std::to_string(x) + " y=" + std::to_string(y) +
                  " yaw=" + std::to_string(heading) + " rad");
        }
      }
    }
    return path;
  }

  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader_{"nav2_core", "nav2_core::GlobalPlanner"};
  std::shared_ptr<nav2_core::GlobalPlanner> lattice_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("omni_planner")};
};
}  // namespace robot_costmap_plugins

PLUGINLIB_EXPORT_CLASS(robot_costmap_plugins::OmniPlanner, nav2_core::GlobalPlanner)
