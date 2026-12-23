// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#include <gtest/gtest.h>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Pose.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Sphere.hh>
#include "robot_gpu_camera/BatchRays.hh"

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
  ASSERT_TRUE(robot_gpu_camera::CastBatch(ecm, camera, rays, hits));
  ASSERT_EQ(hits.size(), 1u);
  EXPECT_NEAR(hits[0].point.X(), 2.75, .001);
  EXPECT_NEAR(hits[0].point.Y(), 0., .001);

  sdf::Sphere sphere;
  sphere.SetRadius(.1);
  sdf::Geometry obstacle;
  obstacle.SetType(sdf::GeometryType::SPHERE);
  obstacle.SetSphereShape(sphere);
  const auto id = add(2.3, obstacle);
  ASSERT_TRUE(robot_gpu_camera::CastBatch(ecm, camera, rays, hits));
  EXPECT_NEAR(hits[0].point.X(), .2, .001);  // Near clip must not expose the wall.
  ecm.SetComponentData<components::Pose>(id, gz::math::Pose3d(3, 2.3, 0, 0, 0, 0));
  ASSERT_TRUE(robot_gpu_camera::CastBatch(ecm, camera, rays, hits));
  EXPECT_NEAR(hits[0].point.X(), 2.75, .001);

  // An unsupported collision must send the entire frame to the native backend.
  add(3., sdf::Geometry());
  EXPECT_FALSE(robot_gpu_camera::CastBatch(ecm, camera, rays, hits));
}

TEST(BatchRays, ManyRaysAcrossThreadsMatchTheSingleThreadedAnswer)
{
  setenv("FLOW_CPU_CAMERA_THREADS", "4", 1);
  gz::sim::EntityComponentManager ecm;
  const auto camera = ecm.CreateEntity();
  ecm.CreateComponent(camera, components::Pose({0, 0, 0, 0, 0, 0}));
  sdf::Sphere shape;
  shape.SetRadius(1.);
  sdf::Geometry geometry;
  geometry.SetType(sdf::GeometryType::SPHERE);
  geometry.SetSphereShape(shape);
  const auto id = ecm.CreateEntity();
  ecm.CreateComponent(id, components::Pose({5, 0, 0, 0, 0, 0}));
  ecm.CreateComponent(id, components::Collision());
  ecm.CreateComponent(id, components::Geometry(geometry));
  std::vector<components::RayInfo> rays;
  // A single leaf never exercises the shared traversal stack. Add branches
  // with different depths on the left and right of the image.
  for (int i = 0; i < 80; ++i)
  {
    const auto other = ecm.CreateEntity();
    ecm.CreateComponent(other, components::Pose({6. + i % 6, 2.7 + .1 * i, 0, 0, 0, 0}));
    ecm.CreateComponent(other, components::Collision());
    ecm.CreateComponent(other, components::Geometry(geometry));
  }
  for (int i = 0; i < 101; ++i)
    rays.push_back({{0, 0, 0}, {8, (i - 50) * 0.05, 0}});
  std::vector<components::RaycastResultInfo> threaded, single;
  robot_gpu_camera::BatchCaster caster;
  for (int frame = 0; frame < 16; ++frame)
    ASSERT_TRUE(caster.Cast(ecm, camera, rays, threaded));
  setenv("FLOW_CPU_CAMERA_THREADS", "1", 1);
  robot_gpu_camera::BatchCaster one;
  ASSERT_TRUE(one.Cast(ecm, camera, rays, single));
  ASSERT_EQ(threaded.size(), rays.size());
  int hit = 0;
  for (size_t i = 0; i < rays.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(threaded[i].fraction, single[i].fraction) << i;
    hit += threaded[i].fraction >= 0;
  }
  EXPECT_GT(hit, 10);
  EXPECT_LT(hit, 101);
}

TEST(BatchRays, CachedShapesAreBuiltOnceAndFollowPosesAndGeometry)
{
  gz::sim::EntityComponentManager ecm;
  const auto camera = ecm.CreateEntity();
  ecm.CreateComponent(camera, components::Pose({0, 0, 0, 0, 0, 0}));
  const std::vector<components::RayInfo> rays{{{0, 0, 0}, {6, 0, 0}}};
  std::vector<components::RaycastResultInfo> hits;
  const auto sphere = [](double radius) {
      sdf::Sphere shape;
      shape.SetRadius(radius);
      sdf::Geometry geometry;
      geometry.SetType(sdf::GeometryType::SPHERE);
      geometry.SetSphereShape(shape);
      return geometry;
    };
  const auto id = ecm.CreateEntity();
  ecm.CreateComponent(id, components::Pose({3, 0, 0, 0, 0, 0}));
  ecm.CreateComponent(id, components::Collision());
  ecm.CreateComponent(id, components::Geometry(sphere(.5)));

  robot_gpu_camera::BatchCaster caster;
  ASSERT_TRUE(caster.Cast(ecm, camera, rays, hits));
  EXPECT_NEAR(hits[0].point.X(), 2.5, .001);
  EXPECT_EQ(caster.ShapeBuilds(), 1u);
  // A static scene reuses the shape on every later exposure.
  for (int i = 0; i < 5; ++i)
    ASSERT_TRUE(caster.Cast(ecm, camera, rays, hits));
  EXPECT_EQ(caster.ShapeBuilds(), 1u);
  // A moved collision follows its new pose without a rebuild.
  ecm.SetComponentData<components::Pose>(id, gz::math::Pose3d(4, 0, 0, 0, 0, 0));
  ASSERT_TRUE(caster.Cast(ecm, camera, rays, hits));
  EXPECT_NEAR(hits[0].point.X(), 3.5, .001);
  EXPECT_EQ(caster.ShapeBuilds(), 1u);
  // A geometry change rebuilds just that shape.
  ecm.SetComponentData<components::Geometry>(id, sphere(1.));
  ASSERT_TRUE(caster.Cast(ecm, camera, rays, hits));
  EXPECT_NEAR(hits[0].point.X(), 3.0, .001);
  EXPECT_EQ(caster.ShapeBuilds(), 2u);
  // A disabled collision stops occluding.
  ecm.CreateComponent(id, components::CollisionEnabled(false));
  ASSERT_TRUE(caster.Cast(ecm, camera, rays, hits));
  EXPECT_LT(hits[0].fraction, 0.);
}
}  // namespace
