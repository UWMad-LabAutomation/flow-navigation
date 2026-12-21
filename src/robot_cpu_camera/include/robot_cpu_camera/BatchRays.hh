// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#pragma once

#include <vector>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/components/RaycastData.hh>

namespace robot_cpu_camera
{
// Return false rather than omit any unsupported collision from the frame.
bool CastBatch(const gz::sim::EntityComponentManager &ecm, gz::sim::Entity camera,
  const std::vector<gz::sim::components::RayInfo> &rays,
  std::vector<gz::sim::components::RaycastResultInfo> &hits);
}  // namespace robot_cpu_camera
