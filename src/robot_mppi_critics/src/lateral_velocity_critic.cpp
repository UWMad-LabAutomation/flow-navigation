// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "nav2_mppi_controller/critic_function.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace mppi::critics
{
// If MPPI relies on strafing that the downstream gate will suppress, it
// drifts off the path and can repeatedly stop just above the lateral cap.
class LateralVelocityCritic final : public CriticFunction
{
public:
  void initialize() override
  {
    auto get = parameters_handler_->getParamGetter(name_);
    get(zones_, "lateral_zones", std::vector<double>{}, ParameterType::Static);
    get(cap_, "lateral_cap", 0.f, ParameterType::Static);
    get(weight_, "cost_weight", 24.f, ParameterType::Static);
    if (zones_.empty() || zones_.size() % 4 || !std::isfinite(cap_) || cap_ <= 0 ||
      !std::isfinite(weight_) || weight_ <= 0)
    {
      throw std::invalid_argument("Invalid lab lateral zones, speed cap or weight");
    }
  }

  void score(CriticData & data) override
  {
    if (!enabled_ || !data.motion_model->isHolonomic()) {return;}
    const auto & p = data.state.pose.pose.position;
    const auto & goal = data.goal.position;
    // Keep close alignment, the mill and the doorway maneuvers holonomic.
    if (std::hypot(p.x - goal.x, p.y - goal.y) < 0.75) {return;}
    for (size_t i = 0; i < zones_.size(); i += 4) {
      if (p.x >= zones_[i] && p.y >= zones_[i + 1] &&
        p.x <= zones_[i + 2] && p.y <= zones_[i + 3])
      {
        return;
      }
    }
    // Score excess lateral distance. The limiter still decides whether to
    // hold for a moving scene, and collision monitoring remains mandatory.
    const auto & vy = data.state.vy;
    for (size_t i = 0; i < vy.shape(0); ++i) {
      float excess = 0.f;
      for (size_t j = 0; j < vy.shape(1); ++j) {
        excess += std::max(0.f, std::abs(vy(i, j)) - cap_);
      }
      data.costs(i) += weight_ * data.model_dt * excess;
    }
  }

private:
  std::vector<double> zones_;
  float cap_{}, weight_{};
};
}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::LateralVelocityCritic, mppi::critics::CriticFunction)
