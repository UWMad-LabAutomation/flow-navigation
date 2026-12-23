// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#include <algorithm>
#include <cmath>
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "robot_costmap_plugins/passing_zone.hpp"

namespace robot_costmap_plugins
{
// The depth tracker sends an oriented rectangle on the pedestrian's side
// of a corridor. Overlay it before inflation. No scan or static mark is
// modified when an old rectangle moves, is cancelled or times out.
class PassingLayer final : public nav2_costmap_2d::Layer
{
  using Points = PassingZone::Points;

public:
  void onInitialize() override
  {
    zone_.listen(node_.lock(), callback_group_);
    current_ = enabled_ = true;
  }

  bool isClearable() override {return false;}
  void reset() override {zone_.reset();}

  void updateBounds(
    double, double, double, double * min_x, double * min_y, double * max_x, double * max_y) override
  {
    const auto expand = [&](const Points & points) {
        for (const auto & p : points) {
          *min_x = std::min(*min_x, double(p.x));
          *min_y = std::min(*min_y, double(p.y));
          *max_x = std::max(*max_x, double(p.x));
          *max_y = std::max(*max_y, double(p.y));
        }
      };
    expand(active_);  // The master costmap will reconstruct this region from its other layers.
    active_ = zone_.points(layered_costmap_->getGlobalFrameID(), *tf_);
    expand(active_);
  }

  void updateCosts(nav2_costmap_2d::Costmap2D & grid, int x0, int y0, int x1, int y1) override
  {
    if (active_.empty()) {return;}
    const auto & a = active_[0];
    const double ux = active_[1].x - a.x, uy = active_[1].y - a.y;
    const double vx = active_[3].x - a.x, vy = active_[3].y - a.y;
    const double area = ux * vy - uy * vx;
    if (std::abs(area) < 1.e-5) {return;}
    for (int j = y0; j < y1; ++j) {
      for (int i = x0; i < x1; ++i) {
        double x, y;
        grid.mapToWorld(i, j, x, y);
        x -= a.x;
        y -= a.y;
        const double u = (x * vy - y * vx) / area;
        const double v = (y * ux - x * uy) / area;
        if (u >= 0. && u <= 1. && v >= 0. && v <= 1. &&
          grid.getCost(i, j) < nav2_costmap_2d::LETHAL_OBSTACLE)
        {
          grid.setCost(i, j, nav2_costmap_2d::LETHAL_OBSTACLE);
        }
      }
    }
  }

private:
  PassingZone zone_;
  Points active_;
};
}  // namespace robot_costmap_plugins

PLUGINLIB_EXPORT_CLASS(robot_costmap_plugins::PassingLayer, nav2_costmap_2d::Layer)
