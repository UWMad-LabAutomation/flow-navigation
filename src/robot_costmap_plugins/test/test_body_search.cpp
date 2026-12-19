// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#include <sstream>
#include <vector>
#include "gtest/gtest.h"
#include "robot_costmap_plugins/body_search.hpp"

namespace
{
using robot_costmap_plugins::HeightMap;
using robot_costmap_plugins::bodySearch;
using nav2_costmap_2d::Costmap2D;

// A 0.58 m square base and a block across the straight line from (0, -0.8) to
// (0, 0.8). The only way past is to slide around one end of it.
HeightMap blockScene(double block_half_width)
{
  std::stringstream input;
  input << "80 80 -2 -2 1 -0.75 0.25\n"
        << "Base 0 0 .29 .29 0 .35 0 1\n"
        << "block 0 0 " << block_half_width << " .1 0 .6\n";
  for (int i = 0; i < 6400; ++i) {input << "0 ";}
  HeightMap m;
  m.load(input);
  return m;
}

geometry_msgs::msg::PoseStamped pose(double x, double y, double yaw)
{
  geometry_msgs::msg::PoseStamped p;
  p.header.frame_id = "map";
  p.pose.position.x = x;
  p.pose.position.y = y;
  robot_costmap_plugins::setYaw(p, yaw);
  return p;
}

TEST(BodySearch, SlidesAroundABlockWithTheWholeBodyClear)
{
  const auto heights = blockScene(.4);
  const auto start = pose(0, -.8, M_PI / 2), goal = pose(0, .8, M_PI / 2);
  const auto path = bodySearch(heights, start, goal, [] {return false;});
  ASSERT_GT(path.poses.size(), 2u);
  EXPECT_NEAR(path.poses.back().pose.position.y, .8, 1e-9);
  double widest = 0;
  for (size_t i = 1; i < path.poses.size(); ++i) {
    const auto & a = path.poses[i - 1].pose;
    const auto & b = path.poses[i].pose;
    widest = std::max(widest, std::abs(b.position.x));
    EXPECT_TRUE(
      robot_costmap_plugins::sweepClear(
        heights, {a.position.x, a.position.y, tf2::getYaw(a.orientation)},
        {b.position.x, b.position.y, tf2::getYaw(b.orientation)}, 0.0));
  }
  EXPECT_GT(widest, .69);
}

TEST(BodySearch, ReturnsNothingWhenWalledOffOrCancelled)
{
  const auto start = pose(0, -.8, M_PI / 2), goal = pose(0, .8, M_PI / 2);
  EXPECT_TRUE(bodySearch(blockScene(2.0), start, goal, [] {return false;}).poses.empty());
  EXPECT_TRUE(bodySearch(blockScene(.4), start, goal, [] {return true;}).poses.empty());
}
}  // namespace
