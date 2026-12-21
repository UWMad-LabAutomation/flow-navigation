// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#include "nav2_mppi_controller/critic_function.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "robot_costmap_plugins/height_map.hpp"
#include "robot_costmap_plugins/lift_listener.hpp"

namespace mppi::critics
{
class HeightCritic : public CriticFunction
{
public:
  void initialize() override
  {
    std::string path;
    auto get = parameters_handler_->getParamGetter(name_);
    get(path, "height_file", std::string(""));
    get(margin_, "clearance_margin", 0.0f);
    get(weight_, "clearance_weight", 0.0f);
    if (!std::isfinite(margin_) || margin_ < 0 || margin_ > 0.05f ||
      !std::isfinite(weight_) || weight_ < 0)
    {
      throw std::runtime_error("Invalid HeightCritic clearance parameters");
    }
    heights_.load(path);
    if (!heights_.active() || costmap_ros_->getGlobalFrameID() != "map") {
      throw std::runtime_error("HeightCritic requires the fixed lab map");
    }
    lift_.attach(parent_.lock(), &heights_);
  }
  void score(CriticData & data) override
  {
    heights_.refresh(*costmap_);
    const auto & t = data.trajectories;
    using Clearance = robot_costmap_plugins::HeightMap::Clearance;
    bool all_blocked = true;
    for (size_t i = 0; i < t.x.shape(0); ++i) {
      bool collision = false;
      size_t close_steps = 0;
      for (size_t j = 0; j < t.x.shape(1); ++j) {
        const auto state = heights_.clearance(t.x(i, j), t.y(i, j), t.yaws(i, j), margin_);
        if (state == Clearance::Blocked) {
          collision = true;
          break;
        }
        if (state == Clearance::Near) {++close_steps;}
      }
      if (collision) {
        data.costs(i) += 1.0e6f;
      } else {
        all_blocked = false;
        if (close_steps) {data.costs(i) += weight_ * close_steps / t.x.shape(1);}
      }
    }
    data.fail_flag = data.fail_flag || all_blocked;
  }
private:
  float margin_{}, weight_{};
  robot_costmap_plugins::HeightMap heights_;
  robot_costmap_plugins::LiftListener lift_;
};
}  // namespace mppi::critics
PLUGINLIB_EXPORT_CLASS(mppi::critics::HeightCritic, mppi::critics::CriticFunction)
