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
// A mark reaches the merged costmap only if it was seen in two scans in a row
// and is not right beside an obstacle already in the map. This drops single bad
// returns and walls smeared one cell sideways by localization error.
class ObservedObstacleLayer : public nav2_costmap_2d::ObstacleLayer
{
public:
  void reset() override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i,
    int max_j) override;

protected:
  void raytraceFreespace(
    const nav2_costmap_2d::Observation & obs,
    double * min_x, double * min_y, double * max_x, double * max_y) override;

private:
  // Local costmap indices move with the robot. Remember world cells instead.
  using Cell = std::pair<int64_t, int64_t>;
  std::set<Cell> pending_;
  std::set<Cell> previous_hits_, confirmed_;
  int64_t last_stamp_{-1};
};
}  // namespace robot_costmap_plugins
