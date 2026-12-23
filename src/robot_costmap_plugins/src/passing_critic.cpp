// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#include "nav2_mppi_controller/critic_function.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "robot_costmap_plugins/passing_zone.hpp"

namespace mppi::critics
{
// Score the approach as well as the actual overlap. Waiting until the
// reserved lane intersects the robot leaves too little time to change sides.
class PassingCritic final : public CriticFunction
{
public:
  void initialize() override
  {
    zone_.listen(parent_.lock());
    auto get = parameters_handler_->getParamGetter(name_);
    get(weight_, "cost_weight", 65.f);
    if (!std::isfinite(weight_) || weight_ < 0.f) {
      throw std::runtime_error("Invalid PassingCritic cost_weight");
    }
  }

  void score(CriticData & data) override
  {
    if (!enabled_) {return;}
    const auto points = zone_.points(costmap_ros_->getGlobalFrameID(), *costmap_ros_->getTfBuffer());
    if (points.empty()) {return;}
    const auto & edge = points[0];
    const float dx = points[3].x - edge.x, dy = points[3].y - edge.y;
    const float width = std::hypot(dx, dy);
    if (width < 1.e-3f) {return;}
    const auto & t = data.trajectories;
    for (size_t i = 0; i < t.x.shape(0); ++i) {
      float penalty = 0.f;
      for (size_t j = 0; j < t.x.shape(1); ++j) {
        const float toward = ((t.x(i, j) - edge.x) * dx + (t.y(i, j) - edge.y) * dy) / width;
        // Prefer a center 0.56 m from the reservation. Never reward moving
        // farther toward the wall. The normal footprint checks still apply.
        const float deficit = std::max(0.f, .56f + toward);
        penalty += deficit * deficit;
      }
      data.costs(i) += weight_ * penalty / t.x.shape(1);
    }
  }

private:
  robot_costmap_plugins::PassingZone zone_;
  float weight_{};
};
}  // namespace mppi::critics
PLUGINLIB_EXPORT_CLASS(mppi::critics::PassingCritic, mppi::critics::CriticFunction)
