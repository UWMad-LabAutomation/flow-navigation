// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#include "robot_cpu_camera/BatchRays.hh"

#include <memory>
#include <btBulletCollisionCommon.h>
#include <gz/common/SubMesh.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Geometry.hh>
#include <sdf/Box.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Mesh.hh>
#include <sdf/Sphere.hh>

namespace robot_cpu_camera
{
namespace
{
btVector3 Vector(const gz::math::Vector3d &v)
{
  return btVector3(v.X(), v.Y(), v.Z());
}

// One read-only snapshot per exposure, not one physics-world query per pixel.
// Rebuilding from the ECM also picks up moved, inserted and removed collisions.
class Exposure
{
public:
  bool Add(const sdf::Geometry &geometry, const gz::math::Pose3d &pose)
  {
    std::unique_ptr<btCollisionShape> shape;
    if (const auto *box = geometry.BoxShape())
      shape = std::make_unique<btBoxShape>(Vector(box->Size() * 0.5));
    else if (const auto *sphere = geometry.SphereShape())
      shape = std::make_unique<btSphereShape>(sphere->Radius());
    else if (const auto *cylinder = geometry.CylinderShape())
      shape = std::make_unique<btCylinderShapeZ>(
        btVector3(cylinder->Radius(), cylinder->Radius(), cylinder->Length() / 2));
    else if (const auto *mesh = geometry.MeshShape())
      shape = Mesh(*mesh);
    if (!shape || !pose.IsFinite())
      return false;

    auto &object = objects.emplace_back(std::make_unique<btCollisionObject>());
    object->setCollisionShape(shapes.emplace_back(std::move(shape)).get());
    const auto &q = pose.Rot();
    object->setWorldTransform(btTransform(btQuaternion(q.X(), q.Y(), q.Z(), q.W()),
      Vector(pose.Pos())));
    world.addCollisionObject(object.get());
    return true;
  }

  ~Exposure()
  {
    for (auto &object : objects)
      world.removeCollisionObject(object.get());
  }

  double Fraction(const btVector3 &from, const btVector3 &to) const
  {
    btCollisionWorld::ClosestRayResultCallback result(from, to);
    world.rayTest(from, to, result);
    return result.hasHit() ? result.m_closestHitFraction : -1.0;
  }

private:
  std::unique_ptr<btCollisionShape> Mesh(const sdf::Mesh &source)
  {
    if (!source.Submesh().empty() || source.Optimization() != sdf::MeshOptimization::NONE)
      return nullptr;
    const auto *mesh = gz::sim::loadMesh(source);
    if (!mesh || !mesh->IndexCount())
      return nullptr;
    auto &triangles = meshes.emplace_back(std::make_unique<btTriangleMesh>());
    for (unsigned int i = 0; i < mesh->SubMeshCount(); ++i)
    {
      const auto part = mesh->SubMeshByIndex(i).lock();
      if (!part || part->SubMeshPrimitiveType() != gz::common::SubMesh::TRIANGLES ||
        part->IndexCount() % 3 != 0)
        return nullptr;
      const auto vertex = [&](unsigned int j) {
          return Vector(part->Vertex(part->Index(j)) * source.Scale());
        };
      for (unsigned int j = 0; j < part->IndexCount(); j += 3)
        triangles->addTriangle(vertex(j), vertex(j + 1), vertex(j + 2));
    }
    return std::make_unique<btBvhTriangleMeshShape>(triangles.get(), true);
  }

  std::vector<std::unique_ptr<btTriangleMesh>> meshes;
  std::vector<std::unique_ptr<btCollisionShape>> shapes;
  std::vector<std::unique_ptr<btCollisionObject>> objects;
  btDefaultCollisionConfiguration config;
  btCollisionDispatcher dispatcher{&config};
  btDbvtBroadphase broadphase;
  btCollisionWorld world{&dispatcher, &broadphase, &config};
};
}  // namespace

bool CastBatch(const gz::sim::EntityComponentManager &ecm, gz::sim::Entity camera,
  const std::vector<gz::sim::components::RayInfo> &rays,
  std::vector<gz::sim::components::RaycastResultInfo> &hits)
{
  namespace components = gz::sim::components;
  Exposure snapshot;
  bool complete = true;
  ecm.Each<components::Collision>([&](gz::sim::Entity id, const components::Collision *) {
      const auto *enabled = ecm.Component<components::CollisionEnabled>(id);
      if (enabled && !enabled->Data())
        return true;
      const auto *geometry = ecm.Component<components::Geometry>(id);
      complete = geometry && snapshot.Add(geometry->Data(), gz::sim::worldPose(id, ecm));
      return complete;
    });
  const auto pose = gz::sim::worldPose(camera, ecm);
  if (!complete || !pose.IsFinite())
    return false;

  const auto from = Vector(pose.Pos());
  hits.resize(rays.size());
  for (size_t i = 0; i < rays.size(); ++i)
  {
    const auto to = Vector(pose.Pos() + pose.Rot().RotateVector(rays[i].end));
    hits[i].fraction = snapshot.Fraction(from, to);
    hits[i].point = rays[i].end * hits[i].fraction;
  }
  return true;
}
}  // namespace robot_cpu_camera
