// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#include <cmath>
#include <limits>
#include <vector>
#include "gtest/gtest.h"
#include "robot_clock_relay/throttle.hpp"

using robot_clock_relay::ClockThrottle;
constexpr int64_t kStep = 5000000;  // the lab's 5 ms physics step

TEST(ClockThrottle, KeepsEverySecondStepAt100Hz)
{
  ClockThrottle t(100.0);
  std::vector<int> sent;
  for (int k = 0; k < 20; ++k) {
    if (t.accept(k * kStep)) {sent.push_back(k);}
  }
  EXPECT_EQ(sent, (std::vector<int>{0, 2, 4, 6, 8, 10, 12, 14, 16, 18}));
}

TEST(ClockThrottle, NeverForwardsEarlyAndStaysMonotonic)
{
  ClockThrottle t(50.0);
  int64_t last = -1;
  for (int k = 0; k < 400; ++k) {
    const int64_t ns = k * kStep;
    if (t.accept(ns)) {
      if (last >= 0) {EXPECT_GE(ns - last, 20000000);}
      last = ns;
    }
  }
}

TEST(ClockThrottle, StallAndResetPassThroughAtOnce)
{
  ClockThrottle t(100.0);
  EXPECT_TRUE(t.accept(0));
  EXPECT_FALSE(t.accept(kStep));
  EXPECT_TRUE(t.accept(500 * kStep));
  EXPECT_TRUE(t.accept(3 * kStep));  // reset to an earlier time
  EXPECT_FALSE(t.accept(4 * kStep));
  EXPECT_TRUE(t.accept(3 * kStep));  // back to the last published tick
}

TEST(ClockThrottle, RejectsRatesThatCannotBeAPeriod)
{
  EXPECT_THROW(ClockThrottle(0.0), std::invalid_argument);
  EXPECT_THROW(ClockThrottle(-1.0), std::invalid_argument);
  EXPECT_THROW(ClockThrottle(std::nan("")), std::invalid_argument);
  EXPECT_THROW(ClockThrottle(std::numeric_limits<double>::infinity()), std::invalid_argument);
}
