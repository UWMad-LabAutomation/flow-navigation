// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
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
      return latticePlan(start, goal, cancel_checker);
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
          return around;
        }
      }
      throw;
    }
  }

private:
  HeightMap heights_;
  LiftListener lift_;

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
