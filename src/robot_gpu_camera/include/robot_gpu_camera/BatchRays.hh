// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#pragma once

#include <cstddef>
#include <memory>
#include <vector>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/components/RaycastData.hh>

namespace robot_gpu_camera
{
// Optional optical-Z image in metres. Empty pixels means the caller should
// publish the native ray grid and its matching calibration instead.
struct DepthOutput
{
  unsigned width{}, height{};
  double hfov{}, vfov{}, near{}, far{};
  std::vector<float> pixels;
};

// Keeps one Bullet collision world alive between exposures. A shape (including a mesh BVH)
// is built once per collision and rebuilt only when its geometry changes; each exposure
// only moves the objects whose pose changed and adds or removes inserted or deleted ones.
class BatchCaster
{
public:
  BatchCaster();
  ~BatchCaster();
  BatchCaster(const BatchCaster &) = delete;
  BatchCaster & operator=(const BatchCaster &) = delete;

  // Return false rather than omit any unsupported collision from the frame.
  bool Cast(const gz::sim::EntityComponentManager &ecm, gz::sim::Entity camera,
    const std::vector<gz::sim::components::RayInfo> &rays,
    std::vector<gz::sim::components::RaycastResultInfo> &hits, DepthOutput *depth = nullptr);

  // How many collision shapes have been built since construction (for tests and logs).
  std::size_t ShapeBuilds() const;

  // Seconds the last Cast spent syncing the scene and casting rays, and the object count.
  double LastSyncSeconds() const;
  double LastRaySeconds() const;
  std::size_t Objects() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl;
};

// One-off cast with no cache between calls.
bool CastBatch(const gz::sim::EntityComponentManager &ecm, gz::sim::Entity camera,
  const std::vector<gz::sim::components::RayInfo> &rays,
  std::vector<gz::sim::components::RaycastResultInfo> &hits);
}  // namespace robot_gpu_camera
