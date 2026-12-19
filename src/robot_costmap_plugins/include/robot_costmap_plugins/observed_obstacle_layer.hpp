// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#pragma once

#include <cstdint>
#include <set>
#include <utility>
#include "nav2_costmap_2d/obstacle_layer.hpp"

namespace robot_costmap_plugins
{
// One LaserScan source per layer. Nav2 still performs TF, marking and max merging.
class ObservedObstacleLayer : public nav2_costmap_2d::ObstacleLayer
{
public:
  void reset() override;

protected:
  void raytraceFreespace(
    const nav2_costmap_2d::Observation & obs,
    double * min_x, double * min_y, double * max_x, double * max_y) override;

private:
  // Local costmap indices move with the robot. Remember world cells instead.
  using Cell = std::pair<int64_t, int64_t>;
  std::set<Cell> pending_;
  int64_t last_stamp_{-1};
};
}  // namespace robot_costmap_plugins
