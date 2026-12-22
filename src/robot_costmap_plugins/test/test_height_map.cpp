// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#include <sstream>
#include "gtest/gtest.h"
#include "robot_costmap_plugins/height_map.hpp"
#include "robot_costmap_plugins/sidestep.hpp"
#include "robot_costmap_plugins/staging.hpp"

namespace
{
using robot_costmap_plugins::HeightMap;
using nav2_costmap_2d::Costmap2D;

// Header: width height origin_x origin_y components lift_min lift_max.
// Component: name x y hx hy z0 z1 moving n. Obstacle: name x y hx hy z0 z1.
HeightMap scene(int mask, Costmap2D & grid)
{
  std::stringstream input;
  input << "60 60 -1.5 -1.5 2 -0.75 0.25\n";
  for (int bit : {1, 4}) {
    input << (bit == 1 ? "Base 0 0 .293 .29 0 .35 0 " : "Arm .169 0 .183 .4 .88 1.7 0 ");
    input << "1\nfixture .025 " << (mask & bit ? .475 : 1.4) << " .025 .025 0 2\n";
  }
  for (int i = 0; i < 3600; ++i) {input << (i == 39 * 60 + 30 ? mask : 0) << " ";}
  HeightMap m;
  m.load(input);
  m.refresh(grid);
  return m;
}

TEST(HeightMap, RaisedArmClearsLowButHitsTallDuringTurn)
{
  Costmap2D grid(60, 60, .05, -1.5, -1.5, 0);
  grid.setCost(30, 39, 254);
  const auto low = scene(1, grid);
  const auto tall = scene(7, grid);
  for (int degree = 0; degree < 360; ++degree) {
    EXPECT_FALSE(low.blocked(0, 0, degree * M_PI / 180));
  }
  EXPECT_FALSE(tall.blocked(0, 0, 0));
  std::string reason;
  EXPECT_TRUE(tall.blocked(0, 0, M_PI / 4, &reason));
  EXPECT_EQ(reason, "Arm intersects fixture");
  EXPECT_FALSE(tall.blocked(0, 0, M_PI / 2));
  EXPECT_TRUE(low.blocked(0, .17, 0));
  EXPECT_TRUE(low.blocked(1.3, 0, 0));
}

TEST(HeightMap, SoftClearanceKeepsTightRoutesAndHardCollisionsDistinct)
{
  using Clearance = HeightMap::Clearance;
  Costmap2D grid(60, 60, .05, -1.5, -1.5, 0);
  const auto tall = scene(7, grid);
  const auto low = scene(1, grid);
  EXPECT_EQ(tall.clearance(0, 0, 0, .04), Clearance::Clear);
  EXPECT_EQ(tall.clearance(0, .03, 0, .04), Clearance::Near);
  EXPECT_EQ(tall.clearance(0, .03, 0, 0), Clearance::Clear);
  EXPECT_EQ(tall.clearance(0, .06, 0, .04), Clearance::Blocked);
  EXPECT_EQ(low.clearance(0, .06, 0, .04), Clearance::Clear);
  auto live = scene(0, grid);
  grid.setCost(30, 39, 254);
  live.refresh(grid);
  EXPECT_EQ(live.clearance(0, .03, 0, .04), Clearance::Near);
  EXPECT_EQ(live.clearance(0, .06, 0, .04), Clearance::Blocked);
}

TEST(HeightMap, LiveObstacleAndGridAlignment)
{
  Costmap2D grid(60, 60, .05, -1.5, -1.5, 0);
  auto m = scene(0, grid);
  grid.setCost(30, 39, 254);
  m.refresh(grid);
  EXPECT_TRUE(m.blocked(0, 0, M_PI / 4));
  grid.setCost(30, 39, 0);
  m.refresh(grid);
  EXPECT_FALSE(m.blocked(0, 0, M_PI / 4));
  grid.updateOrigin(-1.4, -1.5);
  EXPECT_THROW(m.refresh(grid), std::runtime_error);
}

TEST(HeightMap, DiagonalWallUsesItsOwnAxesAndCoversBothEnds)
{
  std::stringstream input;
  input << "v2 60 60 -1.5 -1.5 1 -0.75 0.25\n"
        << "Base 0 0 .2 .1 0 .35 0 1\n"
        << "wall 0 0 1 .05 0 2 0.7853981633974483\n";
  for (int i = 0; i < 3600; ++i) {input << "0 ";}
  HeightMap m;
  m.load(input);
  EXPECT_FALSE(m.blocked(-.5, .5, 0));
  EXPECT_TRUE(m.blocked(-.68, -.68, 0));
  EXPECT_TRUE(m.blocked(.68, .68, M_PI / 4));
  EXPECT_TRUE(m.blocked(0, .25, 0));
  EXPECT_FALSE(m.blocked(0, .25, M_PI / 4));
  EXPECT_EQ(m.clearance(0, .25, M_PI / 4, .05), HeightMap::Clearance::Near);
}

// A rail carried at z 1.1-1.3 (at joint position 0) under a sign whose lower
// edge is 1.5 m. The deck-level rail sees the sign only after rising 0.2 m.
HeightMap railScene(Costmap2D & grid)
{
  std::stringstream input;
  input << "60 60 -1.5 -1.5 1 -0.75 0.25\n"
        << "Rail 0 0 .2 .3 1.1 1.3 1 1\n"
        << "sign 0 0 .3 .4 1.5 1.6\n";
  for (int i = 0; i < 3600; ++i) {input << "0 ";}
  HeightMap m;
  m.load(input);
  m.refresh(grid);
  return m;
}

TEST(HeightMap, LiveMarksAcrossTileBoundaries)
{
  Costmap2D grid(60, 60, .05, -1.5, -1.5, 0);
  auto m = railScene(grid);
  m.setLift(0.0);
  // At maximum margin a corner reaches 0.430 m along X. The nearest
  // edge of a mark nine cells away is 0.425 m from the component center.
  const double yaw = std::atan2(.35, .25);
  for (int i = 10; i < 50; ++i) {
    double x, y;
    grid.mapToWorld(i, 30, x, y);
    for (int sign : {-1, 1}) {
      grid.setCost(i + sign * 9, 30, sign > 0 ? 255 : 254);
      m.refresh(grid);
      std::string reason;
      EXPECT_TRUE(m.blocked(x, y, yaw, &reason, .05));
      EXPECT_EQ(reason, "Rail intersects scan/unknown");
      EXPECT_FALSE(m.blocked(x, y, yaw));
      EXPECT_FALSE(m.blocked(x, y, 0, nullptr, .05));
      grid.setCost(i + sign * 9, 30, 0);
      m.refresh(grid);
      EXPECT_FALSE(m.blocked(x, y, yaw, nullptr, .05));
    }
  }
}

TEST(HeightMap, MovingRailFollowsLiftAndSweepsFullStroke)
{
  Costmap2D grid(60, 60, .05, -1.5, -1.5, 0);
  auto m = railScene(grid);
  EXPECT_FALSE(m.liftKnown());
  // Unknown lift is checked over the whole stroke, so the sign is a hazard.
  EXPECT_TRUE(m.blocked(0, 0, 0));
  m.setLift(0.0);
  EXPECT_FALSE(m.blocked(0, 0, 0));
  m.setLift(0.15);  // top at 1.45 m, below the 1.5 m sign
  EXPECT_FALSE(m.blocked(0, 0, 0));
  m.setLift(0.25);  // top at 1.55 m
  std::string reason;
  EXPECT_TRUE(m.blocked(0, 0, 0, &reason));
  EXPECT_EQ(reason, "Rail intersects sign");
  m.setLift(-0.75);
  EXPECT_FALSE(m.blocked(0, 0, 0));
  // A pose that is clear at rest may still block vertical travel.
  m.setLift(0.0);
  EXPECT_TRUE(m.railSweepBlocked(0, 0, 0));
  EXPECT_FALSE(m.railSweepBlocked(0.8, 0, 0));
  // An interval query covers every height in it.
  EXPECT_FALSE(m.blockedAt(0, 0, 0, -0.75, 0.15));
  EXPECT_TRUE(m.blockedAt(0, 0, 0, 0.1, 0.25));
  // Joint positions outside the limits are clamped.
  m.setLift(5.0);
  EXPECT_TRUE(m.blocked(0, 0, 0));
}

geometry_msgs::msg::PoseStamped pose(double x, double y, double yaw)
{
  geometry_msgs::msg::PoseStamped p;
  p.pose.position.x = x;
  p.pose.position.y = y;
  robot_costmap_plugins::setYaw(p, yaw);
  return p;
}

// A 0.58 m square deck in a corridor with 0.66 m between walls on x < 0 and an
// open area on x > 0. The deck fits when aligned but cannot turn in the corridor.
HeightMap corridor(Costmap2D & grid, bool open)
{
  std::stringstream input;
  input << "60 60 -1.5 -1.5 1 -0.75 0.25\n"
        << "Base 0 0 .29 .29 0 .35 0 4\n"
        << "north -.75 .53 .75 .2 0 .35\n"
        << "south -.75 -.53 .75 .2 0 .35\n"
        << "north_far .75 .53 .75 .2 " << (open ? 5 : 0) << " " << (open ? 6 : .35) << "\n"
        << "south_far .75 -.53 .75 .2 " << (open ? 5 : 0) << " " << (open ? 6 : .35) << "\n";
  for (int i = 0; i < 3600; ++i) {input << "0 ";}
  HeightMap m;
  m.load(input);
  m.refresh(grid);
  return m;
}

TEST(Staging, RotatesOnlyWhereTheBodyHasRoom)
{
  using namespace robot_costmap_plugins;  // NOLINT
  Costmap2D grid(60, 60, .05, -1.5, -1.5, 0);
  const auto m = corridor(grid, true);
  const auto start = pose(-1.0, 0, 0);
  const auto goal = pose(1.0, 0, M_PI / 2);
  EXPECT_FALSE(m.blocked(start.pose.position.x, 0, 0));
  EXPECT_TRUE(m.blocked(-0.5, 0, M_PI / 4));  // rotating in the corridor clips a wall
  // The blended turn of the direct approach is rejected somewhere on its way.
  bool blended_blocked = false;
  for (const auto & p : holonomicApproach(start, goal).poses) {
    blended_blocked |= m.blocked(p.pose.position.x, p.pose.position.y, tf2::getYaw(p.pose.orientation));
  }
  EXPECT_TRUE(blended_blocked);
  const auto held = stagedTurn(m, holonomicApproach(start, goal));
  ASSERT_FALSE(held.poses.empty());
  bool turned = false;
  double turn_x = 0;
  for (size_t i = 0; i < held.poses.size(); ++i) {
    const double yaw = tf2::getYaw(held.poses[i].pose.orientation);
    const double x = held.poses[i].pose.position.x;
    if (!turned && std::abs(yaw) > 0.1) {
      turned = true;
      turn_x = x;
    }
    EXPECT_NEAR(yaw, turned ? M_PI / 2 : 0.0, 1e-9);
    if (i > 0 && held.poses[i - 1].pose.position.x == x) {
      // The in-place turn is the only pair of coincident poses.
      EXPECT_TRUE(turned);
    }
  }
  EXPECT_TRUE(turned);
  EXPECT_GT(turn_x, -0.1);  // past the corridor mouth, where the deck can turn
  // The whole staged route is clear, including the turn and 5 mm slides.
  for (size_t i = 1; i < held.poses.size(); ++i) {
    const auto & a = held.poses[i - 1].pose;
    const auto & b = held.poses[i].pose;
    const double yaw_a = tf2::getYaw(a.orientation), yaw_b = tf2::getYaw(b.orientation);
    for (int k = 0; k <= 200; ++k) {
      const double f = k / 200.0;
      EXPECT_FALSE(m.blocked(
          a.position.x + f * (b.position.x - a.position.x),
          a.position.y + f * (b.position.y - a.position.y),
          yaw_a + f * std::remainder(yaw_b - yaw_a, 2 * M_PI)));
    }
  }
}

TEST(Staging, GivesUpWhenNowhereHasRoomOrNoTurnIsNeeded)
{
  using namespace robot_costmap_plugins;  // NOLINT
  Costmap2D grid(60, 60, .05, -1.5, -1.5, 0);
  const auto closed = corridor(grid, false);
  EXPECT_TRUE(stagedTurn(
      closed, holonomicApproach(pose(-1.0, 0, 0), pose(1.0, 0, M_PI / 2))).poses.empty());
  const auto open = corridor(grid, true);
  EXPECT_TRUE(stagedTurn(
      open, holonomicApproach(pose(-1.0, 0, 0), pose(1.0, 0, 0))).poses.empty());
  // A corridor too narrow even for a straight slide cannot be staged either.
  EXPECT_TRUE(stagedTurn(
      open, holonomicApproach(pose(-1.0, 0.2, 0), pose(1.0, 0.2, M_PI / 2))).poses.empty());
}
}  // namespace
