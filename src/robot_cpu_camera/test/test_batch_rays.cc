// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#include <gtest/gtest.h>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Pose.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Sphere.hh>
#include "robot_cpu_camera/BatchRays.hh"

namespace
{
namespace components = gz::sim::components;

TEST(BatchRays, RotatedCameraAndLiveOcclusion)
{
  gz::sim::EntityComponentManager ecm;
  const auto camera = ecm.CreateEntity();
  ecm.CreateComponent(camera, components::Pose({1, 2, 0, 0, 0, M_PI_2}));
  const std::vector<components::RayInfo> rays{{{0, 0, 0}, {6, 0, 0}}};
  std::vector<components::RaycastResultInfo> hits;
  const auto add = [&](double y, const sdf::Geometry &geometry) {
      const auto id = ecm.CreateEntity();
      ecm.CreateComponent(id, components::Pose({1, y, 0, 0, 0, 0}));
      ecm.CreateComponent(id, components::Collision());
      ecm.CreateComponent(id, components::Geometry(geometry));
      return id;
    };
  sdf::Cylinder cylinder;
  cylinder.SetLength(1.);
  cylinder.SetRadius(.25);
  sdf::Geometry wall;
  wall.SetType(sdf::GeometryType::CYLINDER);
  wall.SetCylinderShape(cylinder);
  add(5., wall);
  ASSERT_TRUE(robot_cpu_camera::CastBatch(ecm, camera, rays, hits));
  ASSERT_EQ(hits.size(), 1u);
  EXPECT_NEAR(hits[0].point.X(), 2.75, .001);
  EXPECT_NEAR(hits[0].point.Y(), 0., .001);

  sdf::Sphere sphere;
  sphere.SetRadius(.1);
  sdf::Geometry obstacle;
  obstacle.SetType(sdf::GeometryType::SPHERE);
  obstacle.SetSphereShape(sphere);
  const auto id = add(2.3, obstacle);
  ASSERT_TRUE(robot_cpu_camera::CastBatch(ecm, camera, rays, hits));
  EXPECT_NEAR(hits[0].point.X(), .2, .001);  // Near clip must not expose the wall.
  ecm.SetComponentData<components::Pose>(id, gz::math::Pose3d(3, 2.3, 0, 0, 0, 0));
  ASSERT_TRUE(robot_cpu_camera::CastBatch(ecm, camera, rays, hits));
  EXPECT_NEAR(hits[0].point.X(), 2.75, .001);

  // An unsupported collision must send the entire frame to the native backend.
  add(3., sdf::Geometry());
  EXPECT_FALSE(robot_cpu_camera::CastBatch(ecm, camera, rays, hits));
}
}  // namespace
