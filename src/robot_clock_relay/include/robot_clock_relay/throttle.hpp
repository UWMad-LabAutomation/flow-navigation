// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#pragma once

#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>

namespace robot_clock_relay
{
// Decide which simulation times to forward, from simulation time alone: the first
// one, any that are a full period after the last forwarded, and any that go
// backwards (a simulation reset), so a pause or restart is never held back.
class ClockThrottle
{
public:
  explicit ClockThrottle(double hz)
  {
    if (!(hz > 0.0) || !std::isfinite(hz)) {
      throw std::invalid_argument("clock rate must be positive and finite");
    }
    period_ns_ = static_cast<int64_t>(std::llround(1e9 / hz));
  }

  bool accept(int64_t ns)
  {
    const bool reset = previous_ && ns < *previous_;
    previous_ = ns;
    if (!last_ || reset || ns - *last_ >= period_ns_) {
      last_ = ns;
      return true;
    }
    return false;
  }

private:
  int64_t period_ns_{0};
  std::optional<int64_t> last_, previous_;
};
}  // namespace robot_clock_relay
