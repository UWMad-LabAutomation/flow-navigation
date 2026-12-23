// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#pragma once

#include <vector>
#include <btBulletCollisionCommon.h>
#include "robot_gpu_camera/BatchRays.hh"

namespace robot_gpu_camera
{
// Loaded only on request. A missing driver or failed cast leaves the same
// synchronized collision world available for a full Bullet retry.
struct CudaRays
{
  virtual ~CudaRays() = default;
  virtual void Cast(const btCollisionWorld &world, const gz::math::Pose3d &camera,
    const std::vector<gz::sim::components::RayInfo> &rays,
    std::vector<gz::sim::components::RaycastResultInfo> &hits, DepthOutput *depth) = 0;
};
}  // namespace robot_gpu_camera
