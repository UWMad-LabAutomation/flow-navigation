// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#include <gtest/gtest.h>
#include "robot_costmap_plugins/sidestep.hpp"

namespace
{
using robot_costmap_plugins::sidestep;
using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_costmap_2d::NO_INFORMATION;
using nav2_costmap_2d::FREE_SPACE;

geometry_msgs::msg::PoseStamped pose(double x, double y, double yaw)
{
  geometry_msgs::msg::PoseStamped p;
  p.header.frame_id = "map";
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation.z = std::sin(yaw / 2);
  p.pose.orientation.w = std::cos(yaw / 2);
  return p;
}

class Sidestep : public testing::Test
{
protected:
  nav2_costmap_2d::Costmap2D map{120, 120, 0.05, -3, -3, FREE_SPACE};
  std::vector<geometry_msgs::msg::Point> footprint;
  Sidestep()
  {
    for (double x : {-0.30, 0.36}) {
      for (double y : {-0.40, 0.40}) {
        geometry_msgs::msg::Point p;
        p.x = x;
        p.y = y;
        footprint.push_back(p);
      }
    }
  }
};

TEST_F(Sidestep, MillHeadingBothDirections)
{
  for (double x : {-2.1, 2.1}) {
    auto path = sidestep(map, footprint, pose(0, -.967, M_PI_2), pose(x, -.967, M_PI_2));
    ASSERT_GE(path.poses.size(), 43u);
    EXPECT_DOUBLE_EQ(path.poses.back().pose.position.x, x);
    for (auto & p : path.poses) {
      EXPECT_DOUBLE_EQ(p.pose.position.y, -.967);
      EXPECT_NEAR(tf2::getYaw(p.pose.orientation), M_PI_2, 1e-6);
    }
  }
}

TEST_F(Sidestep, CheckEntireSweptVolume)
{
  const auto a = pose(0, 0, 0), b = pose(0, -2.1, 0);
  map.setCost(67, 45, LETHAL_OBSTACLE);  // Front edge at x=0.36 reaches this cell.
  EXPECT_TRUE(sidestep(map, footprint, a, b).poses.empty());
  map.setCost(67, 45, FREE_SPACE);
  map.setCost(60, 30, NO_INFORMATION);
  EXPECT_TRUE(sidestep(map, footprint, a, b).poses.empty());
  map.setCost(60, 30, FREE_SPACE);
  map.setCost(60, 10, LETHAL_OBSTACLE);  // Leading arm at the goal.
  EXPECT_TRUE(sidestep(map, footprint, a, b).poses.empty());
  map.setCost(60, 10, FREE_SPACE);
  map.setCost(68, 45, LETHAL_OBSTACLE);
  EXPECT_FALSE(sidestep(map, footprint, a, b).poses.empty());
}

TEST_F(Sidestep, DelegateTurnsForwardAndOutOfMap)
{
  const auto a = pose(0, 0, 0);
  for (auto b : {pose(0, 2, M_PI_2), pose(1, 0, 0), pose(0, 2.8, 0)}) {
    EXPECT_TRUE(sidestep(map, footprint, a, b).poses.empty());
  }
}

TEST_F(Sidestep, LabApproachRotatesAcrossYawWrapWhileTranslating)
{
  const auto a = pose(.363, -.872, -1.673);
  const auto b = pose(1.06, -.8, M_PI_2);
  const auto path = robot_costmap_plugins::holonomicApproach(a, b);
  ASSERT_GT(path.poses.size(), 2u);
  EXPECT_EQ(path.poses.front(), a);
  EXPECT_EQ(path.poses.back(), b);
  double yaw = -1.673;
  for (const auto & p : path.poses) {
    const double next = tf2::getYaw(p.pose.orientation);
    EXPECT_LE(std::remainder(next - yaw, 2 * M_PI), 1e-8);
    EXPECT_GE(p.pose.position.y, -.872);
    yaw = next;
  }
}
}  // namespace
