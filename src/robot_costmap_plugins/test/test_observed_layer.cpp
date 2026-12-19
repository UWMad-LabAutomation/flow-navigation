// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#include <gtest/gtest.h>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include "robot_costmap_plugins/observed_obstacle_layer.hpp"

namespace
{
using nav2_costmap_2d::FREE_SPACE;
using nav2_costmap_2d::LETHAL_OBSTACLE;

class Layer : public robot_costmap_plugins::ObservedObstacleLayer
{
public:
  Layer()
  {
    resizeMap(60, 40, 0.05, 0.0, 0.0);
    setCost(20, 10, LETHAL_OBSTACLE);
    enabled_ = true;
    footprint_clearing_enabled_ = false;
    combination_method_ = nav2_costmap_2d::CombinationMethod::Max;
  }

  // Merge into a map with a static wall cell at (30, 20), after marking hits.
  nav2_costmap_2d::Costmap2D merged(std::vector<std::pair<int, int>> marks)
  {
    nav2_costmap_2d::Costmap2D master(60, 40, 0.05, 0.0, 0.0);
    master.setCost(30, 20, LETHAL_OBSTACLE);
    for (auto m : marks) {setCost(m.first, m.second, LETHAL_OBSTACLE);}
    updateCosts(master, 0, 0, 60, 40);
    return master;
  }

  void scan(int ms, std::vector<std::pair<float, float>> points)
  {
    nav2_costmap_2d::Observation obs;
    obs.origin_.x = 0.025;
    obs.origin_.y = 0.525;
    obs.raytrace_max_range_ = 6;
    obs.raytrace_min_range_ = 0.25;
    auto & cloud = *obs.cloud_;
    cloud.header.stamp.sec = ms / 1000;
    cloud.header.stamp.nanosec = (ms % 1000) * 1000000;
    sensor_msgs::PointCloud2Modifier mod(cloud);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(points.size());
    if (!points.empty()) {
      sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y");
      for (auto p : points) {
        *x = p.first;
        *y = p.second;
        ++x;
        ++y;
      }
    }
    double x0 = 10, y0 = 10, x1 = -10, y1 = -10;
    raytraceFreespace(obs, &x0, &y0, &x1, &y1);
  }
};

TEST(Clearing, RequiresTwoDistinctCrossings)
{
  Layer map;
  map.setCost(4, 10, LETHAL_OBSTACLE);
  map.setCost(20, 11, LETHAL_OBSTACLE);
  map.scan(100, {{4, .525}, {4, .525}});
  map.scan(100, {{4, .525}});
  EXPECT_EQ(map.getCost(20, 10), LETHAL_OBSTACLE);
  map.scan(600, {{4, .525}});
  EXPECT_EQ(map.getCost(20, 10), FREE_SPACE);
  EXPECT_EQ(map.getCost(4, 10), LETHAL_OBSTACLE);
  EXPECT_EQ(map.getCost(20, 11), LETHAL_OBSTACLE);
}

TEST(Clearing, RetainOccludedUnseenAndConfirmedHits)
{
  Layer map;
  for (int ms : {100, 600, 1100}) {
    map.scan(ms, {{.75, .525}, {2, 1.0}, {2, .1}, {NAN, .525}, {INFINITY, .525}});
  }
  EXPECT_EQ(map.getCost(20, 10), LETHAL_OBSTACLE);
  map.scan(1200, {{2, .525}});
  map.scan(1300, {{2, .525}, {1.025, .525}});
  map.scan(1400, {{2, .525}});
  EXPECT_EQ(map.getCost(20, 10), LETHAL_OBSTACLE);
  map.scan(1500, {});
  map.scan(1600, {{2, .525}});
  map.scan(3000, {{2, .525}});
  map.scan(100, {{2, .525}});
  EXPECT_EQ(map.getCost(20, 10), LETHAL_OBSTACLE);
}

TEST(Clearing, UseMeasuredSegmentInsteadOfRoundedEndpoints)
{
  Layer map;
  map.setCost(16, 10, LETHAL_OBSTACLE);
  map.setCost(16, 11, LETHAL_OBSTACLE);
  for (int ms : {100, 600}) {
    map.scan(ms, {{2.001, .596}});
  }
  EXPECT_EQ(map.getCost(16, 10), LETHAL_OBSTACLE);
  EXPECT_EQ(map.getCost(16, 11), FREE_SPACE);
}

TEST(Clearing, RollingWindowRetainsWorldCoordinates)
{
  Layer map;
  map.scan(100, {{2, .525}});
  map.updateOrigin(-0.25, 0);
  map.setCost(20, 10, LETHAL_OBSTACLE);
  map.scan(600, {{2, .525}});
  EXPECT_EQ(map.getCost(25, 10), FREE_SPACE);
  EXPECT_EQ(map.getCost(20, 10), LETHAL_OBSTACLE);
}
TEST(Marking, NeedsTwoScansAndIgnoresCellsBesideTheMap)
{
  Layer map;
  const std::vector<std::pair<float, float>> points{{1.025, 1.025}, {1.575, 1.025}};
  map.scan(100, points);
  auto first = map.merged({{20, 20}, {31, 20}});
  EXPECT_EQ(first.getCost(20, 20), FREE_SPACE);
  map.scan(600, points);
  auto second = map.merged({{20, 20}, {31, 20}});
  EXPECT_EQ(second.getCost(20, 20), LETHAL_OBSTACLE);
  EXPECT_EQ(second.getCost(31, 20), FREE_SPACE);
  EXPECT_EQ(map.getCost(31, 20), LETHAL_OBSTACLE);
}
}  // namespace
