// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#include "robot_costmap_plugins/observed_obstacle_layer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace robot_costmap_plugins
{
void ObservedObstacleLayer::reset()
{
  std::lock_guard<mutex_t> lock(*getMutex());
  pending_.clear();
  previous_hits_.clear();
  confirmed_.clear();
  last_stamp_ = -1;
  ObstacleLayer::reset();
}

void ObservedObstacleLayer::raytraceFreespace(
  const nav2_costmap_2d::Observation & obs,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  using nav2_costmap_2d::FREE_SPACE;
  using nav2_costmap_2d::LETHAL_OBSTACLE;
  const auto & cloud = *obs.cloud_;
  const auto & time = cloud.header.stamp;
  const int64_t stamp = int64_t{time.sec} * 1000000000LL + time.nanosec;
  // A buffered scan may be reused for many map updates. Never count it twice.
  if (stamp == last_stamp_) {return;}
  if (stamp < last_stamp_ || stamp - last_stamp_ > 1000000000LL) {
    pending_.clear();
    previous_hits_.clear();
  }
  last_stamp_ = stamp;
  const double ox = obs.origin_.x, oy = obs.origin_.y;
  unsigned int sx, sy;
  if (cloud.data.empty() || !worldToMap(ox, oy, sx, sy)) {
    pending_.clear();
    previous_hits_.clear();
    return;
  }

  std::set<Cell> crossed;
  std::set<Cell> hits;
  // Rolling windows shift by whole cells. Quantize only the origin so the
  // current indices are exact even for maps with a fractional-cell offset.
  const int64_t col = std::llround(origin_x_ / resolution_);
  const int64_t row = std::llround(origin_y_ / resolution_);
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y");
  for (; x != x.end(); ++x, ++y) {
    const double range = std::hypot(*x - ox, *y - oy);
    if (!std::isfinite(range) || range <= 0.0) {continue;}
    unsigned int hx, hy;
    if (worldToMap(*x, *y, hx, hy)) {
      hits.emplace(col + hx, row + hy);
    }

    // Traverse the actual ray between grid boundaries. Rasterizing between rounded
    // endpoint indices can skip a crossed cell or clear a neighboring one.
    const double limit = std::min(obs.raytrace_max_range_, range - 2 * resolution_);
    const double dx = (*x - ox) / range, dy = (*y - oy) / range;
    const double inf = std::numeric_limits<double>::infinity();
    const double step_x = dx == 0 ? inf : resolution_ / std::abs(dx);
    const double step_y = dy == 0 ? inf : resolution_ / std::abs(dy);
    double tx = dx == 0 ? inf : (origin_x_ + (sx + (dx > 0)) * resolution_ - ox) / dx;
    double ty = dy == 0 ? inf : (origin_y_ + (sy + (dy > 0)) * resolution_ - oy) / dy;
    int i = sx, j = sy;
    for (double t = 0; t < limit && i >= 0 && j >= 0 &&
      i < static_cast<int>(size_x_) && j < static_cast<int>(size_y_); )
    {
      const double next = std::min(tx, ty);
      // Ignore corner grazes, the blind zone, and the last two cells before a hit.
      if (std::min(next, limit) - std::max(t, obs.raytrace_min_range_) >= 0.25 * resolution_) {
        if (getCost(i, j) == LETHAL_OBSTACLE) {
          crossed.emplace(col + i, row + j);
        } else if (getCost(i, j) != FREE_SPACE) {
          double wx, wy;
          mapToWorld(i, j, wx, wy);
          setCost(i, j, FREE_SPACE);
          confirmed_.erase({col + i, row + j});
          touch(wx, wy, min_x, min_y, max_x, max_y);
        }
      }
      t = next;
      if (tx == next) {i += dx > 0 ? 1 : -1; tx += step_x;}
      if (ty == next) {j += dy > 0 ? 1 : -1; ty += step_y;}
    }
  }

  // A current endpoint wins over any other beam crossing the same cell.
  for (const auto & hit : hits) {crossed.erase(hit);}
  for (const auto & key : crossed) {
    if (!pending_.count(key)) {continue;}
    const unsigned int i = key.first - col, j = key.second - row;
    double wx, wy;
    mapToWorld(i, j, wx, wy);
    setCost(i, j, FREE_SPACE);
    confirmed_.erase(key);
    touch(wx, wy, min_x, min_y, max_x, max_y);
  }
  pending_.swap(crossed);

  // Confirm hits also seen within one cell in the previous scan.
  for (const auto & hit : hits) {
    for (int di = -1; di <= 1; ++di) {
      for (int dj = -1; dj <= 1; ++dj) {
        if (previous_hits_.count({hit.first + di, hit.second + dj})) {
          confirmed_.insert(hit);
        }
      }
    }
  }
  previous_hits_.swap(hits);
}

void ObservedObstacleLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j)
{
  using nav2_costmap_2d::LETHAL_OBSTACLE;
  std::lock_guard<mutex_t> lock(*getMutex());
  const int64_t col = std::llround(origin_x_ / resolution_);
  const int64_t row = std::llround(origin_y_ / resolution_);
  const int width = size_x_, height = size_y_;
  // The master grid holds only the earlier (static map) layers at this point.
  const auto beside_map = [&](int i, int j) {
      if (master_grid.getCost(i, j) == LETHAL_OBSTACLE) {return false;}
      for (int u = std::max(0, i - 1); u <= std::min(width - 1, i + 1); ++u) {
        for (int v = std::max(0, j - 1); v <= std::min(height - 1, j + 1); ++v) {
          if (master_grid.getCost(u, v) == LETHAL_OBSTACLE) {return true;}
        }
      }
      return false;
    };
  // Hide untrusted marks for this merge only; they stay in the layer.
  std::vector<unsigned int> hidden;
  for (int j = std::max(0, min_j); j < std::min(height, max_j); ++j) {
    for (int i = std::max(0, min_i); i < std::min(width, max_i); ++i) {
      const unsigned int index = getIndex(i, j);
      if (costmap_[index] == LETHAL_OBSTACLE &&
        (!confirmed_.count({col + i, row + j}) || beside_map(i, j)))
      {
        hidden.push_back(index);
        costmap_[index] = nav2_costmap_2d::NO_INFORMATION;
      }
    }
  }
  ObstacleLayer::updateCosts(master_grid, min_i, min_j, max_i, max_j);
  for (const unsigned int index : hidden) {costmap_[index] = LETHAL_OBSTACLE;}
}
}  // namespace robot_costmap_plugins

PLUGINLIB_EXPORT_CLASS(robot_costmap_plugins::ObservedObstacleLayer, nav2_costmap_2d::Layer)
