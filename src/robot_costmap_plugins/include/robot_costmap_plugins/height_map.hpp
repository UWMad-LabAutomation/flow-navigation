// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#pragma once

#include <algorithm>
#include <atomic>
#include <cmath>
#include <fstream>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>
#include "nav2_costmap_2d/costmap_2d.hpp"

namespace robot_costmap_plugins
{
// Each component has its own list of SDF bounds that overlap its height range
// at any lift position. Index candidates by the 5 cm cell containing the
// rotated component's center. Components carried by the vertical rail move
// with the lift joint position (metres from the exported travel pose); the
// lift is checked at its current position or over its whole sweep.
class HeightMap
{
  struct Box
  {
    std::string name;
    double x, y, hx, hy;
    double z0{-1e9}, z1{1e9};
    double c{1.0}, s{0.0};
  };
  struct Component
  {
    Box shape;
    bool moving{false};
    std::vector<Box> solids;
    // Candidate IDs for cell i occupy [offsets[i], offsets[i+1]).
    std::vector<size_t> offsets;
    std::vector<int> nearby;
  };
  std::vector<Component> body_;
  std::vector<Box> live_;
  // Coarser bins keep the per-refresh work small for live scan marks.
  static constexpr int tile = 4;
  int tile_cols_{}, live_radius_{};
  std::vector<std::vector<unsigned int>> live_tiles_;
  std::vector<int> masks_;
  int width_{}, height_{};
  double ox_{}, oy_{};
  double lift_min_{0}, lift_max_{0};
  struct Lift
  {
    std::atomic<double> value{std::nan("")};
    Lift() = default;
    Lift(const Lift & o) {value = o.value.load();}
    Lift & operator=(const Lift & o) {value = o.value.load(); return *this;}
    double load() const {return value.load();}
    void store(double v) {value = v;}
  } lift_;
  static constexpr double res = 0.05;


  static Box readBox(std::istream & in, bool oriented)
  {
    Box b;
    double yaw = 0.0;
    if (!(in >> b.name >> b.x >> b.y >> b.hx >> b.hy >> b.z0 >> b.z1) || b.hx <= 0 ||
      b.hy <= 0 || !(b.z0 <= b.z1) || (oriented && !(in >> yaw)) || !std::isfinite(yaw))
    {
      throw std::runtime_error("Invalid lab box");
    }
    b.c = std::cos(yaw);
    b.s = std::sin(yaw);
    return b;
  }

public:
  static constexpr double max_margin = 0.05;
  enum class Clearance {Clear, Near, Blocked};

  bool active() const {return !body_.empty();}

  // Joint travel limits and the live joint position. Until a position is
  // known, moving components are checked over their whole range.
  void setLift(double q)
  {
    lift_.store(std::isfinite(q) ? std::clamp(q, lift_min_, lift_max_) : std::nan(""));
  }
  bool liftKnown() const {return std::isfinite(lift_.load());}

  double clearanceMargin(double x, double y, double yaw, double cap) const
  {
    const double q = lift_.load();
    const double lo = std::isfinite(q) ? q : lift_min_;
    const double hi = std::isfinite(q) ? q : lift_max_;
    return touchMargin(x, y, yaw, lo, hi, std::clamp(cap, 0.0, max_margin));
  }

  // One pass over the candidates. The padded body first touches a box when the
  // margin reaches the largest per-axis separation divided by how much one
  // unit of margin widens that axis, so the smallest such margin is a distance
  // gradient: <= 0 blocked, in (0, margin] near, above margin clear. nearness
  // (optional) gets 1 - gap / margin in [0, 1) for Near, 0 for Clear.
  Clearance clearance(
    double x, double y, double yaw, double margin, double * nearness = nullptr) const
  {
    margin = std::clamp(margin, 0.0, max_margin);
    const double gap = clearanceMargin(x, y, yaw, margin);
    if (nearness) {
      *nearness = (gap <= 0.0 || margin <= 0.0) ? 1.0 : std::max(0.0, 1.0 - gap / margin);
    }
    if (gap <= 0.0) {return Clearance::Blocked;}
    if (gap > margin) {
      if (nearness) {*nearness = 0.0;}
      return Clearance::Clear;
    }
    return margin > 0.0 ? Clearance::Near : Clearance::Blocked;
  }

  // Smallest margin in (0, cap] at which the body touches anything, else a value
  // above cap. Returns <= 0 when it already touches or leaves the map at margin 0.
  double touchMargin(
    double x, double y, double yaw, double q0, double q1, double cap) const
  {
    if (!std::isfinite(x + y + yaw + q0 + q1)) {return 0.0;}
    const double c = std::cos(yaw), s = std::sin(yaw), a = std::abs(c), b = std::abs(s);
    double best = cap + 1.0;
    for (const auto & part : body_) {
      const auto & body = part.shape;
      const double z0 = body.z0 + (part.moving ? q0 : 0.0);
      const double z1 = body.z1 + (part.moving ? q1 : 0.0);
      const double px = x + c * body.x - s * body.y, py = y + s * body.x + c * body.y;
      const double hx0 = a * body.hx + b * body.hy, hy0 = b * body.hx + a * body.hy;
      const double widen = a + b;  // map-edge growth per unit of margin
      const double edge = std::min(
        std::min(px - hx0 - ox_, ox_ + width_ * res - px - hx0),
        std::min(py - hy0 - oy_, oy_ + height_ * res - py - hy0));
      if (edge < 0.0) {return 0.0;}
      best = std::min(best, edge / widen);
      const auto gapTo = [&](const Box & ob) {
          if (ob.z1 < z0 || ob.z0 > z1) {return best;}
          const double dx = ob.x - px, dy = ob.y - py;
          const double ca = std::abs(c * ob.c + ob.s * s);
          const double sa = std::abs(s * ob.c - c * ob.s);
          // Slack of each axis at margin 0, over its margin coefficient.
          const double g1 = (std::abs(ob.c * dx + ob.s * dy) - ca * body.hx - sa * body.hy -
            ob.hx) / (ca + sa);
          const double g2 = (std::abs(ob.c * dy - ob.s * dx) - sa * body.hx - ca * body.hy -
            ob.hy) / (sa + ca);
          const double g3 = std::abs(c * dx + s * dy) - body.hx - ca * ob.hx - sa * ob.hy;
          const double g4 = std::abs(c * dy - s * dx) - body.hy - sa * ob.hx - ca * ob.hy;
          return std::min(best, std::max(std::max(g1, g2), std::max(g3, g4)));
        };
      const int i = int((px - ox_) / res), j = int((py - oy_) / res);
      const int cell = j * width_ + i;
      for (size_t k = part.offsets[cell]; k < part.offsets[cell + 1]; ++k) {
        best = gapTo(part.solids[part.nearby[k]]);
        if (best <= 0.0) {return best;}
      }
      if (!live_.empty()) {
        for (unsigned int k : live_tiles_[(j / tile) * tile_cols_ + i / tile]) {
          best = gapTo(live_[k]);
          if (best <= 0.0) {return best;}
        }
      }
    }
    return best;
  }

  void load(const std::string & path)
  {
    body_.clear();
    if (path.empty()) {return;}
    std::ifstream in(path);
    load(in);
  }

  void load(std::istream & in)
  {
    body_.clear();
    live_.clear();
    // Version 2 adds the obstacle's yaw after its local half sizes and height limits.
    const bool oriented = (in >> std::ws).peek() == 'v';
    if (oriented) {
      std::string version;
      if (!(in >> version) || version != "v2") {
        throw std::runtime_error("Unknown lab height map version");
      }
    }
    int count;
    if (!(in >> width_ >> height_ >> ox_ >> oy_ >> count >> lift_min_ >> lift_max_) ||
      width_ <= 0 || height_ <= 0 || count <= 0 || lift_min_ > 0 || lift_max_ < 0)
    {
      throw std::runtime_error("Invalid lab height map");
    }
    tile_cols_ = (width_ - 1) / tile + 1;
    live_tiles_.clear();
    live_tiles_.resize(size_t(tile_cols_) * ((height_ - 1) / tile + 1));
    live_radius_ = 0;
    for (int i = 0; i < count; ++i) {
      auto & part = body_.emplace_back();
      int moving;
      if (!(in >> part.shape.name >> part.shape.x >> part.shape.y >> part.shape.hx >>
        part.shape.hy >> part.shape.z0 >> part.shape.z1 >> moving) ||
        part.shape.hx <= 0 || part.shape.hy <= 0 || !(part.shape.z0 <= part.shape.z1))
      {
        throw std::runtime_error("Invalid lab component");
      }
      part.moving = moving != 0;
      const double r = std::hypot(part.shape.hx + max_margin, part.shape.hy + max_margin);
      // Include the boundary cell even at exact contact, for every orientation.
      const double span = std::min<double>(std::max(width_, height_), std::ceil(r / res) + 1);
      live_radius_ = std::max(live_radius_, int(span));
      int n;
      if (!(in >> n) || n <= 0) {throw std::runtime_error("Missing static bounds");}
      part.solids.reserve(n);
      for (int k = 0; k < n; ++k) {
        part.solids.push_back(readBox(in, oriented));
      }
      // Count first, then fill contiguous cell lists in file order. This avoids
      // a separate vector and repeated allocations for each component and cell.
      const auto visit = [&](auto emit) {
          for (int k = 0; k < n; ++k) {
            const auto & ob = part.solids[k];
            const double hx = std::abs(ob.c) * ob.hx + std::abs(ob.s) * ob.hy;
            const double hy = std::abs(ob.s) * ob.hx + std::abs(ob.c) * ob.hy;
            const int x0 = std::max(0, int((ob.x - hx - r - ox_) / res));
            const int y0 = std::max(0, int((ob.y - hy - r - oy_) / res));
            const int x1 = std::min(width_ - 1, int((ob.x + hx + r - ox_) / res));
            const int y1 = std::min(height_ - 1, int((ob.y + hy + r - oy_) / res));
            for (int j = y0; j <= y1; ++j) {
              for (int u = x0; u <= x1; ++u) {emit(j * width_ + u, k);}
            }
          }
        };
      auto & offsets = part.offsets;
      offsets.resize(size_t(width_) * height_ + 1);
      visit([&](int cell, int) {++offsets[cell + 1];});
      std::partial_sum(offsets.begin(), offsets.end(), offsets.begin());
      part.nearby.resize(offsets.back());
      auto next = offsets;
      visit([&](int cell, int k) {part.nearby[next[cell]++] = k;});
    }
    masks_.resize(width_ * height_);
    for (int & mask : masks_) {
      if (!(in >> mask) || mask < 0 || mask > 7) {
        throw std::runtime_error("Invalid occupancy mask");
      }
    }
  }

  void refresh(const nav2_costmap_2d::Costmap2D & grid)
  {
    if (std::abs(grid.getResolution() - res) > 1e-6 ||
      std::abs(grid.getOriginX() - ox_) > 1e-5 || std::abs(grid.getOriginY() - oy_) > 1e-5 ||
      int(grid.getSizeInCellsX()) != width_ || int(grid.getSizeInCellsY()) != height_)
    {
      throw std::runtime_error("Lab collision grid does not match Nav2 map");
    }
    // Preserve unknown-height scan marks in otherwise free space at all heights.
    live_.clear();
    for (auto & bin : live_tiles_) {bin.clear();}
    const auto * costs = grid.getCharMap();
    for (int j = 0; j < height_; ++j) {
      for (int i = 0; i < width_; ++i) {
        const int cell = j * width_ + i;
        if (!masks_[cell] && costs[cell] >= 254) {
          // Index by component center. Keep scan order within each tile.
          const int x0 = std::max(0, i - live_radius_) / tile;
          const int x1 = (i + std::min(live_radius_, width_ - 1 - i)) / tile;
          const int y0 = std::max(0, j - live_radius_) / tile;
          const int y1 = (j + std::min(live_radius_, height_ - 1 - j)) / tile;
          for (int y = y0; y <= y1; ++y) {
            for (int x = x0; x <= x1; ++x) {
              live_tiles_[y * tile_cols_ + x].push_back(live_.size());
            }
          }
          live_.push_back({"scan/unknown", ox_ + (i + .5) * res,
            oy_ + (j + .5) * res, res / 2, res / 2});
        }
      }
    }
  }

  // Collision at the live lift position (whole range until it is known). A
  // margin (up to 5 cm) widens every component for extra clearance.
  bool blocked(
    double x, double y, double yaw, std::string * reason = nullptr, double margin = 0.0) const
  {
    const double q = lift_.load();
    return std::isfinite(q) ? blockedAt(x, y, yaw, q, q, reason, margin) :
           blockedAt(x, y, yaw, lift_min_, lift_max_, reason, margin);
  }

  // Collision for any lift position in [q0, q1]: moving components cover every
  // height they can occupy in that interval.
  bool blockedAt(
    double x, double y, double yaw, double q0, double q1,
    std::string * reason = nullptr, double margin = 0.0) const
  {
    if (!std::isfinite(x + y + yaw + q0 + q1)) {return true;}
    margin = std::clamp(margin, 0.0, max_margin);
    const double c = std::cos(yaw), s = std::sin(yaw), a = std::abs(c), b = std::abs(s);
    for (const auto & part : body_) {
      const auto & body = part.shape;
      const double z0 = body.z0 + (part.moving ? q0 : 0.0);
      const double z1 = body.z1 + (part.moving ? q1 : 0.0);
      const double px = x + c * body.x - s * body.y, py = y + s * body.x + c * body.y;
      const double bx = body.hx + margin, by = body.hy + margin;
      const double hx = a * bx + b * by, hy = b * bx + a * by;
      if (px - hx < ox_ || py - hy < oy_ || px + hx > ox_ + width_ * res ||
        py + hy > oy_ + height_ * res)
      {
        if (reason) {*reason = body.name + " outside map";}
        return true;
      }
      const auto intersects = [&](const Box & ob) {
          if (ob.z1 < z0 || ob.z0 > z1) {return false;}
          const double dx = ob.x - px, dy = ob.y - py;
          // Test both boxes' axes. World bounds are only for the cell index.
          const double ca = std::abs(c * ob.c + s * ob.s);
          const double sa = std::abs(s * ob.c - c * ob.s);
          if (std::abs(ob.c * dx + ob.s * dy) > ca * bx + sa * by + ob.hx ||
            std::abs(ob.c * dy - ob.s * dx) > sa * bx + ca * by + ob.hy ||
            std::abs(c * dx + s * dy) > bx + ca * ob.hx + sa * ob.hy ||
            std::abs(c * dy - s * dx) > by + sa * ob.hx + ca * ob.hy)
          {
            return false;
          }
          if (reason) {*reason = body.name + " intersects " + ob.name;}
          return true;
        };
      const int i = int((px - ox_) / res), j = int((py - oy_) / res);
      const int cell = j * width_ + i;
      for (size_t k = part.offsets[cell]; k < part.offsets[cell + 1]; ++k) {
        if (intersects(part.solids[part.nearby[k]])) {return true;}
      }
      if (!live_.empty()) {
        for (unsigned int k : live_tiles_[(j / tile) * tile_cols_ + i / tile]) {
          if (intersects(live_[k])) {return true;}
        }
      }
    }
    return false;
  }

  // True if the rail can travel its full stroke at this pose (rail at rest).
  bool railSweepBlocked(double x, double y, double yaw, std::string * reason = nullptr) const
  {
    return blockedAt(x, y, yaw, lift_min_, lift_max_, reason);
  }
};
}  // namespace robot_costmap_plugins
