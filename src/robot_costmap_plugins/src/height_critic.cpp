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
    bool all_blocked = true;
    for (size_t i = 0; i < t.x.shape(0); ++i) {
      bool collision = false;
      for (size_t j = 0; j < t.x.shape(1); ++j) {
        if (heights_.blocked(t.x(i, j), t.y(i, j), t.yaws(i, j))) {
          collision = true;
          break;
        }
      }
      if (collision) {data.costs(i) += 1.0e6f;} else {all_blocked = false;}
    }
    data.fail_flag = data.fail_flag || all_blocked;
  }
private:
  robot_costmap_plugins::HeightMap heights_;
  robot_costmap_plugins::LiftListener lift_;
};
}  // namespace mppi::critics
PLUGINLIB_EXPORT_CLASS(mppi::critics::HeightCritic, mppi::critics::CriticFunction)
