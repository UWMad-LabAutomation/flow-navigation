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

TEST(HeightMap, ClearanceGradientAgreesWithBlockedAtEveryPose)
{
  using Clearance = HeightMap::Clearance;
  Costmap2D grid(60, 60, .05, -1.5, -1.5, 0);
  const auto tall = scene(7, grid);
  const double margin = .04;
  double last = -1.0;
  for (int k = 0; k <= 40; ++k) {
    const double y = k * .0025, yaw = k * .07;
    double near = -1.0;
    const auto state = tall.clearance(.0, y, yaw, margin, &near);
    // The single pass must classify like the two-pass blocked() tests.
    const bool hard = tall.blocked(0, y, yaw, nullptr, 0.0);
    const bool padded = tall.blocked(0, y, yaw, nullptr, margin);
    EXPECT_EQ(state == Clearance::Blocked, hard) << "pose " << k;
    EXPECT_EQ(state == Clearance::Near, padded && !hard) << "pose " << k;
    EXPECT_GE(near, 0.0);
    EXPECT_LE(near, 1.0);
  }
  // Moving closer inside the margin never lowers the penalty.
  for (double y : {.0, .01, .02, .03, .04}) {
    double near = 0.0;
    tall.clearance(0, y, 0, margin, &near);
    EXPECT_GE(near, last);
    last = near;
  }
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

TEST(Staging, ForwardHeadingsTurnAroundInsteadOfSlidingBackward)
{
  const auto pose = [](double x, double y, double yaw) {
      geometry_msgs::msg::PoseStamped p;
      p.pose.position.x = x;
      p.pose.position.y = y;
      p.pose.orientation.z = std::sin(yaw / 2);
      p.pose.orientation.w = std::cos(yaw / 2);
      return p;
    };
  const auto line = [&](double yaw, int n = 40) {
      nav_msgs::msg::Path path;  // travels +y at the given heading
      for (int i = 0; i <= n; ++i) {path.poses.push_back(pose(0, i * .1, yaw));}
      return path;
    };
  using robot_costmap_plugins::forwardHeadings;
  using robot_costmap_plugins::travelAngle;
  // Backward, forward and pure-sideways starts are told apart by the first tangent.
  EXPECT_NEAR(std::abs(travelAngle(line(-M_PI / 2))), M_PI, 1e-6);
  EXPECT_NEAR(travelAngle(line(M_PI / 2)), 0.0, 1e-6);
  EXPECT_NEAR(travelAngle(line(0.0)), M_PI / 2, 1e-6);
  EXPECT_TRUE(std::isnan(travelAngle(line(0.0, 1))));
  // Camera view: +-30 degrees is kept, behind and sideways are turned for, and a
  // replan after a turn keeps turning from 15 degrees.
  using robot_costmap_plugins::leavesCameraView;
  EXPECT_FALSE(leavesCameraView(0.0, false));
  EXPECT_FALSE(leavesCameraView(29.0 * M_PI / 180, false));
  EXPECT_TRUE(leavesCameraView(-31.0 * M_PI / 180, false));
  EXPECT_TRUE(leavesCameraView(M_PI / 2, false));
  EXPECT_TRUE(leavesCameraView(M_PI, false));
  EXPECT_FALSE(leavesCameraView(14.0 * M_PI / 180, true));
  EXPECT_TRUE(leavesCameraView(20.0 * M_PI / 180, true));
  EXPECT_FALSE(leavesCameraView(std::nan(""), false));

  const auto turned = forwardHeadings(line(-M_PI / 2));
  ASSERT_FALSE(turned.poses.empty());
  // Spin to face +y first, drive facing +y, spin back to the goal heading.
  EXPECT_NEAR(tf2::getYaw(turned.poses.front().pose.orientation), -M_PI / 2, 1e-6);
  EXPECT_NEAR(tf2::getYaw(turned.poses[1].pose.orientation), M_PI / 2, 1e-6);
  EXPECT_NEAR(tf2::getYaw(turned.poses[20].pose.orientation), M_PI / 2, 1e-6);
  EXPECT_NEAR(tf2::getYaw(turned.poses.back().pose.orientation), -M_PI / 2, 1e-6);
  EXPECT_NEAR(turned.poses.back().pose.position.y, 4.0, 1e-9);

  // Spinning later keeps the start heading until that pose, then turns there.
  const auto later = forwardHeadings(line(-M_PI / 2), 10);
  ASSERT_FALSE(later.poses.empty());
  for (size_t i = 0; i <= 10; ++i) {
    EXPECT_NEAR(tf2::getYaw(later.poses[i].pose.orientation), -M_PI / 2, 1e-6) << i;
  }
  EXPECT_NEAR(tf2::getYaw(later.poses[11].pose.orientation), M_PI / 2, 1e-6);
  EXPECT_NEAR(later.poses[11].pose.position.y, 1.0, 1e-9);

  // A half turn can be pinned to a direction with a mid pose: from -90 to +90 degrees,
  // counter-clockwise passes 0 (east), clockwise passes 180 (west).
  const auto ccw = forwardHeadings(line(-M_PI / 2), 10, 0.5, 1.0, true, 1);
  const auto cw = forwardHeadings(line(-M_PI / 2), 10, 0.5, 1.0, true, -1);
  ASSERT_EQ(ccw.poses.size(), later.poses.size() + 1);
  ASSERT_EQ(cw.poses.size(), later.poses.size() + 1);
  EXPECT_NEAR(tf2::getYaw(ccw.poses[11].pose.orientation), 0.0, 1e-6);
  EXPECT_NEAR(std::abs(tf2::getYaw(cw.poses[11].pose.orientation)), M_PI, 1e-6);
  EXPECT_NEAR(ccw.poses[11].pose.position.y, 1.0, 1e-9);  // still the same spot
  EXPECT_NEAR(tf2::getYaw(ccw.poses[12].pose.orientation), M_PI / 2, 1e-6);
  // A small turn needs no mid pose.
  EXPECT_EQ(forwardHeadings(line(0.0), 10, 0.5, 1.0, true, 1).poses.size(), later.poses.size());

  EXPECT_TRUE(forwardHeadings(line(-M_PI / 2, 5)).poses.empty());  // short routes
  EXPECT_TRUE(forwardHeadings(line(-M_PI / 2), 40).poses.empty());  // no pose left to turn at
}

TEST(Staging, LaterSidewaysLegIsFoundAndOnlyRewrittenFromThere)
{
  const auto pose = [](double x, double y, double yaw) {
      geometry_msgs::msg::PoseStamped p;
      p.pose.position.x = x;
      p.pose.position.y = y;
      p.pose.orientation.z = std::sin(yaw / 2);
      p.pose.orientation.w = std::cos(yaw / 2);
      return p;
    };
  using robot_costmap_plugins::firstOffCameraView;
  using robot_costmap_plugins::forwardHeadings;
  const double limit = 30.0 * M_PI / 180.0;
  // 3 m north facing north, then 3 m east still facing north (a sideways slide).
  nav_msgs::msg::Path path;
  for (int i = 0; i <= 30; ++i) {path.poses.push_back(pose(0, i * .1, M_PI / 2));}
  for (int i = 1; i <= 30; ++i) {path.poses.push_back(pose(i * .1, 3.0, M_PI / 2));}
  const size_t off = firstOffCameraView(path, limit);
  ASSERT_LT(off, path.poses.size());
  EXPECT_GE(off, 20u);  // the lookahead sees the corner a little early
  EXPECT_LE(off, 33u);
  const auto fixed = forwardHeadings(path, off, 0.5, 1.0, false);
  ASSERT_FALSE(fixed.poses.empty());
  // Before the spin the route's own (forward) headings are untouched.
  EXPECT_NEAR(tf2::getYaw(fixed.poses[5].pose.orientation), M_PI / 2, 1e-6);
  // After it the base faces its travel direction, east.
  EXPECT_NEAR(tf2::getYaw(fixed.poses[fixed.poses.size() - 10].pose.orientation), 0.0, 1e-6);
  // A forward route, and a final approach that turns to the goal heading, are in view.
  nav_msgs::msg::Path straight;
  for (int i = 0; i <= 30; ++i) {straight.poses.push_back(pose(0, i * .1, M_PI / 2));}
  EXPECT_EQ(firstOffCameraView(straight, limit), straight.poses.size());
  straight.poses.back() = pose(0, 3.0, -M_PI / 2);
  straight.poses[29] = pose(0, 2.9, 0.0);
  EXPECT_EQ(firstOffCameraView(straight, limit), straight.poses.size());
}

TEST(Staging, FirstBlockedPoseFindsWhereTheWholeBodyFirstHits)
{
  using robot_costmap_plugins::firstBlockedPose;
  Costmap2D grid(60, 60, .05, -1.5, -1.5, 0);
  const auto tall = scene(7, grid);
  const auto pose = [](double x, double y, double yaw) {
      geometry_msgs::msg::PoseStamped p;
      p.pose.position.x = x;
      p.pose.position.y = y;
      p.pose.orientation.z = std::sin(yaw / 2);
      p.pose.orientation.w = std::cos(yaw / 2);
      return p;
    };
  // North along x = 0.025 from y = -1.0: the raised arm (half-width 0.4) touches the
  // fixture at y = 0.45 - 0.4 = 0.05, which is pose 21 of the route.
  nav_msgs::msg::Path hit;
  for (int i = 0; i <= 40; ++i) {hit.poses.push_back(pose(0.025, -1.0 + i * .05, 0.0));}
  const size_t at = firstBlockedPose(tall, hit);
  ASSERT_LT(at, hit.poses.size());
  EXPECT_GE(at, 20u);
  EXPECT_LE(at, 22u);
  // A path that stays clear of it reports the route size, and a blocked start reports 0.
  nav_msgs::msg::Path clear;
  for (int i = 0; i <= 20; ++i) {clear.poses.push_back(pose(0.025, -1.0 + i * .05, 0.0));}
  EXPECT_EQ(firstBlockedPose(tall, clear), clear.poses.size());
  nav_msgs::msg::Path inside;
  inside.poses = {pose(0.025, 0.3, 0.0), pose(0.025, 0.2, 0.0), pose(0.025, 0.1, 0.0)};
  EXPECT_EQ(firstBlockedPose(tall, inside), 0u);
  // A tighter margin finds the hit no later than margin 0 does.
  EXPECT_LE(firstBlockedPose(tall, hit, 0.04), at);
}

TEST(Staging, GradualHeadingsTurnWhileDrivingAtALimitedRate)
{
  const auto pose = [](double x, double y, double yaw) {
      geometry_msgs::msg::PoseStamped p;
      p.pose.position.x = x;
      p.pose.position.y = y;
      p.pose.orientation.z = std::sin(yaw / 2);
      p.pose.orientation.w = std::cos(yaw / 2);
      return p;
    };
  using robot_costmap_plugins::gradualHeadings;
  // 4 m north while facing south: a 180 degree turn that no spin has room for.
  nav_msgs::msg::Path path;
  for (int i = 0; i <= 80; ++i) {path.poses.push_back(pose(0, i * .05, -M_PI / 2));}
  const auto turned = gradualHeadings(path, 0, 1.2);
  ASSERT_FALSE(turned.poses.empty());
  EXPECT_NEAR(tf2::getYaw(turned.poses.front().pose.orientation), -M_PI / 2, 1e-9);
  for (size_t i = 1; i + 1 < turned.poses.size(); ++i) {
    const double dy = std::hypot(
      turned.poses[i].pose.position.x - turned.poses[i - 1].pose.position.x,
      turned.poses[i].pose.position.y - turned.poses[i - 1].pose.position.y);
    const double dturn = std::abs(std::remainder(
        tf2::getYaw(turned.poses[i].pose.orientation) -
        tf2::getYaw(turned.poses[i - 1].pose.orientation), 2 * M_PI));
    EXPECT_LE(dturn, 1.2 * dy + 1e-9) << i;  // never faster than the allowed rate
  }
  // 180 degrees at 1.2 rad/m takes about 2.6 m; by 3.5 m it faces north.
  EXPECT_NEAR(tf2::getYaw(turned.poses[70].pose.orientation), M_PI / 2, 0.05);
  // Poses before `from` keep their headings, and the route is too short otherwise.
  const auto later = gradualHeadings(path, 20, 1.2);
  EXPECT_NEAR(tf2::getYaw(later.poses[10].pose.orientation), -M_PI / 2, 1e-9);
  EXPECT_TRUE(gradualHeadings(path, 80, 1.2).poses.empty());
}

TEST(Staging, TimeEstimateScoresReverseAndSidewaysSlowAndNudgeGoesAhead)
{
  using robot_costmap_plugins::estimateSeconds;
  using robot_costmap_plugins::TimeModel;
  using robot_costmap_plugins::withForwardNudge;
  const auto pose = [](double x, double y, double yaw) {
      geometry_msgs::msg::PoseStamped p;
      p.pose.position.x = x;
      p.pose.position.y = y;
      tf2::Quaternion q;
      q.setRPY(0, 0, yaw);
      p.pose.orientation = tf2::toMsg(q);
      return p;
    };
  TimeModel m;  // 0.40 forward, 0.05 reverse and sideways, 1.2 rad/s
  const auto drive = [&](double yaw) {
      nav_msgs::msg::Path path;  // 1 m along +x at the given heading
      path.poses = {pose(0, 0, yaw), pose(0.5, 0, yaw), pose(1.0, 0, yaw)};
      return path;
    };
  EXPECT_NEAR(estimateSeconds(drive(0.0), m), 1.0 / 0.40, 1e-9);        // forward
  EXPECT_NEAR(estimateSeconds(drive(M_PI), m), 1.0 / 0.05, 1e-9);       // backing up
  EXPECT_NEAR(estimateSeconds(drive(M_PI / 2), m), 1.0 / 0.05, 1e-9);   // sideways
  // A spin in place costs its angle over the yaw rate; translation and turn overlap.
  nav_msgs::msg::Path spin;
  spin.poses = {pose(0, 0, 0.0), pose(0, 0, M_PI)};
  EXPECT_NEAR(estimateSeconds(spin, m), M_PI / 1.2, 1e-9);
  nav_msgs::msg::Path both;
  both.poses = {pose(0, 0, 0.0), pose(0.2, 0, M_PI / 2)};
  EXPECT_NEAR(estimateSeconds(both, m), std::max(0.2 / 0.40, (M_PI / 2) / 1.2), 1e-9);
  EXPECT_DOUBLE_EQ(estimateSeconds(nav_msgs::msg::Path{}, m), 0.0);

  // The nudge drives straight ahead along the start heading, then rejoins the route.
  nav_msgs::msg::Path route;
  route.poses = {pose(0, 0, -M_PI / 2), pose(0, 0.1, -M_PI / 2), pose(0, 0.2, -M_PI / 2)};
  const auto nudged = withForwardNudge(route, 0.2);
  ASSERT_EQ(nudged.poses.size(), route.poses.size() + 1);
  EXPECT_NEAR(nudged.poses[1].pose.position.x, 0.0, 1e-9);
  EXPECT_NEAR(nudged.poses[1].pose.position.y, -0.2, 1e-9);  // facing -y, so ahead is -y
  EXPECT_NEAR(nudged.poses[2].pose.position.y, 0.1, 1e-9);   // rejoins at the second pose
  EXPECT_TRUE(withForwardNudge(route, 0.0).poses.empty());

  // Backing 0.5 m blind to spin is slower than driving 0.2 m ahead, spinning, and returning.
  const auto back = [&]() {
      nav_msgs::msg::Path path;
      path.poses = {pose(0, 0, -M_PI / 2), pose(0, 0.5, -M_PI / 2), pose(0, 0.5, M_PI / 2),
        pose(0, 2.0, M_PI / 2)};
      return path;
    }();
  const auto ahead = [&]() {
      nav_msgs::msg::Path path;
      path.poses = {pose(0, 0, -M_PI / 2), pose(0, -0.2, -M_PI / 2), pose(0, -0.2, M_PI / 2),
        pose(0, 2.0, M_PI / 2)};
      return path;
    }();
  EXPECT_LT(estimateSeconds(ahead, m), estimateSeconds(back, m));
}
