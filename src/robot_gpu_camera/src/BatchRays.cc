// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#include "robot_gpu_camera/BatchRays.hh"
#include "CudaRays.hh"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdlib>
#include <dlfcn.h>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>
#include <btBulletCollisionCommon.h>
#include <gz/common/SubMesh.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <sdf/Box.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Mesh.hh>
#include <sdf/Sphere.hh>

namespace robot_gpu_camera
{
namespace
{
btVector3 Vector(const gz::math::Vector3d &v)
{
  return btVector3(v.X(), v.Y(), v.Z());
}

// Avoid formatting every dimension of every collision as text at camera rate.
struct ShapeKey
{
  sdf::GeometryType kind;
  std::array<double, 3> dimensions{};
  std::string uri, submesh;
  sdf::MeshOptimization optimization{sdf::MeshOptimization::NONE};

  bool operator!=(const ShapeKey &other) const
  {
    return kind != other.kind || dimensions != other.dimensions || uri != other.uri ||
      submesh != other.submesh || optimization != other.optimization;
  }
};

ShapeKey Key(const sdf::Geometry &geometry)
{
  ShapeKey key{};
  key.kind = geometry.Type();
  if (const auto *box = geometry.BoxShape())
    key.dimensions = {box->Size().X(), box->Size().Y(), box->Size().Z()};
  else if (const auto *sphere = geometry.SphereShape())
    key.dimensions = {sphere->Radius()};
  else if (const auto *cylinder = geometry.CylinderShape())
    key.dimensions = {cylinder->Radius(), cylinder->Length()};
  else if (const auto *mesh = geometry.MeshShape())
  {
    key.dimensions = {mesh->Scale().X(), mesh->Scale().Y(), mesh->Scale().Z()};
    key.uri = mesh->Uri();
    key.submesh = mesh->Submesh();
    key.optimization = mesh->Optimization();
  }
  return key;
}

// The standard DBVT broadphase reuses traversal stacks indexed by Bullet worker
// number. Our std::threads are not Bullet workers and can share the same index.
// Reuse only the read-only trees, with a private stack per casting thread.
struct CameraBroadphase final : btDbvtBroadphase
{
  void rayTest(const btVector3 &from, const btVector3 &to, btBroadphaseRayCallback &ray,
    const btVector3 &lo, const btVector3 &hi) override
  {
    struct Visitor final : btDbvt::ICollide
    {
      explicit Visitor(btBroadphaseRayCallback &cb) : callback(cb) {}
      void Process(const btDbvtNode *leaf) override
      {
        callback.process(static_cast<const btDbvtProxy *>(leaf->data));
      }
      btBroadphaseRayCallback &callback;
    } visitor(ray);
    thread_local btAlignedObjectArray<const btDbvtNode *> stack;
    for (const auto &tree : m_sets)
      tree.rayTestInternal(tree.m_root, from, to, ray.m_rayDirectionInverse,
        ray.m_signs, ray.m_lambda_max, lo, hi, stack, visitor);
  }
};

struct Item
{
  ShapeKey key;
  std::unique_ptr<btTriangleMesh> triangles;
  std::unique_ptr<btCollisionShape> shape;
  std::unique_ptr<btCollisionObject> object;
  btTransform pose;
  bool seen{false};
};

std::unique_ptr<btCollisionShape> Mesh(const sdf::Mesh &source,
  std::unique_ptr<btTriangleMesh> &triangles)
{
  if (!source.Submesh().empty() || source.Optimization() != sdf::MeshOptimization::NONE)
    return nullptr;
  const auto *mesh = gz::sim::loadMesh(source);
  if (!mesh || !mesh->IndexCount())
    return nullptr;
  triangles = std::make_unique<btTriangleMesh>();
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

std::unique_ptr<btCollisionShape> Shape(const sdf::Geometry &geometry,
  std::unique_ptr<btTriangleMesh> &triangles)
{
  if (const auto *box = geometry.BoxShape())
    return std::make_unique<btBoxShape>(Vector(box->Size() * 0.5));
  if (const auto *sphere = geometry.SphereShape())
    return std::make_unique<btSphereShape>(sphere->Radius());
  if (const auto *cylinder = geometry.CylinderShape())
    return std::make_unique<btCylinderShapeZ>(
      btVector3(cylinder->Radius(), cylinder->Radius(), cylinder->Length() / 2));
  if (const auto *mesh = geometry.MeshShape())
    return Mesh(*mesh, triangles);
  return nullptr;
}

btTransform Transform(const gz::math::Pose3d &pose)
{
  const auto &q = pose.Rot();
  return btTransform(btQuaternion(q.X(), q.Y(), q.Z(), q.W()), Vector(pose.Pos()));
}

bool SameTransform(const btTransform &a, const btTransform &b)
{
  return a.getOrigin() == b.getOrigin() && a.getRotation() == b.getRotation();
}
}  // namespace

struct BatchCaster::Impl
{
  void *library{};
  std::unique_ptr<CudaRays> gpu;
  bool initialized{false};

  void SelectBackend()
  {
    initialized = true;
    const auto *mode = std::getenv("FLOW_CAMERA_BACKEND");
    if (mode && std::string(mode) == "cpu") return;
    library = dlopen("$ORIGIN/libflow_camera_cuda.so", RTLD_NOW | RTLD_LOCAL);
    auto create = library ? reinterpret_cast<CudaRays *(*)()>(
      dlsym(library, "CreateFlowCudaRays")) : nullptr;
    if (create)
      gpu.reset(create());
    else
      std::cerr << "FLOW camera using Bullet: " << dlerror() << '\n';
  }

  ~Impl()
  {
    gpu.reset();
    if (library) dlclose(library);
    for (auto &entry : items)
      world.removeCollisionObject(entry.second.object.get());
  }

  // Bring the world up to date with the ECM. Returns false if any collision is unsupported.
  bool Sync(const gz::sim::EntityComponentManager &ecm)
  {
    namespace components = gz::sim::components;
    for (auto &entry : items)
      entry.second.seen = false;
    // The lab attaches hundreds of collisions to the same link. Share its
    // transform within this exposure only, including on the CUDA path.
    std::unordered_map<gz::sim::Entity, gz::math::Pose3d> parents;
    bool complete = true;
    ecm.Each<components::Collision>([&](gz::sim::Entity id, const components::Collision *) {
        const auto *enabled = ecm.Component<components::CollisionEnabled>(id);
        if (enabled && !enabled->Data())
          return true;
        const auto *geometry = ecm.Component<components::Geometry>(id);
        const auto *parent = ecm.Component<components::ParentEntity>(id);
        const auto *local = ecm.Component<components::Pose>(id);
        gz::math::Pose3d pose;
        if (parent && local)
        {
          auto [entry, inserted] = parents.try_emplace(parent->Data());
          if (inserted) entry->second = gz::sim::worldPose(parent->Data(), ecm);
          pose = entry->second * local->Data();
        }
        else
          pose = gz::sim::worldPose(id, ecm);
        complete = geometry && pose.IsFinite() && Update(id, geometry->Data(), pose);
        return complete;
      });
    if (!complete)
      return false;
    for (auto it = items.begin(); it != items.end();)
    {
      if (it->second.seen)
      {
        ++it;
        continue;
      }
      world.removeCollisionObject(it->second.object.get());
      it = items.erase(it);
    }
    return true;
  }

  bool Update(gz::sim::Entity id, const sdf::Geometry &geometry, const gz::math::Pose3d &pose)
  {
    const auto key = Key(geometry);
    const auto transform = Transform(pose);
    auto found = items.find(id);
    if (found != items.end() && found->second.key != key)
    {
      world.removeCollisionObject(found->second.object.get());
      items.erase(found);
      found = items.end();
    }
    if (found == items.end())
    {
      Item item;
      item.shape = Shape(geometry, item.triangles);
      if (!item.shape)
        return false;
      ++builds;
      item.key = key;
      item.object = std::make_unique<btCollisionObject>();
      item.object->setCollisionShape(item.shape.get());
      item.object->setWorldTransform(transform);
      item.pose = transform;
      world.addCollisionObject(item.object.get());
      found = items.emplace(id, std::move(item)).first;
    }
    else if (!SameTransform(found->second.pose, transform))
    {
      found->second.object->setWorldTransform(transform);
      found->second.pose = transform;
      world.updateSingleAabb(found->second.object.get());
    }
    found->second.seen = true;
    return true;
  }

  double Fraction(const btVector3 &from, const btVector3 &to) const
  {
    btCollisionWorld::ClosestRayResultCallback result(from, to);
    world.rayTest(from, to, result);
    return result.hasHit() ? result.m_closestHitFraction : -1.0;
  }

  std::unordered_map<gz::sim::Entity, Item> items;
  std::size_t builds{0};
  // Ray-cast threads: FLOW_CPU_CAMERA_THREADS, else half the cores up to 4.
  std::size_t threads{[] {
      if (const char *text = std::getenv("FLOW_CPU_CAMERA_THREADS"))
        return static_cast<std::size_t>(std::clamp(std::strtol(text, nullptr, 10), 1L, 4L));
      return std::max<std::size_t>(1, std::min<std::size_t>(
        4, std::thread::hardware_concurrency() / 2));
    }()};
  double syncSeconds{0}, raySeconds{0};
  btDefaultCollisionConfiguration config;
  btCollisionDispatcher dispatcher{&config};
  CameraBroadphase broadphase;
  mutable btCollisionWorld world{&dispatcher, &broadphase, &config};
};

BatchCaster::BatchCaster()
: impl(std::make_unique<Impl>()) {}
BatchCaster::~BatchCaster() = default;

std::size_t BatchCaster::ShapeBuilds() const {return this->impl->builds;}
double BatchCaster::LastSyncSeconds() const {return this->impl->syncSeconds;}
double BatchCaster::LastRaySeconds() const {return this->impl->raySeconds;}
std::size_t BatchCaster::Objects() const {return this->impl->items.size();}

bool BatchCaster::Cast(const gz::sim::EntityComponentManager &ecm, gz::sim::Entity camera,
  const std::vector<gz::sim::components::RayInfo> &rays,
  std::vector<gz::sim::components::RaycastResultInfo> &hits, DepthOutput *depth)
{
  using Clock = std::chrono::steady_clock;
  const auto begin = Clock::now();
  const auto pose = gz::sim::worldPose(camera, ecm);
  if (!pose.IsFinite() || !this->impl->Sync(ecm))
    return false;
  const auto synced = Clock::now();
  const auto from = Vector(pose.Pos());
  hits.resize(rays.size());
  if (depth) depth->pixels.clear();
  this->impl->syncSeconds = std::chrono::duration<double>(synced - begin).count();
  if (!this->impl->initialized) this->impl->SelectBackend();
  if (this->impl->gpu)
  {
    try
    {
      this->impl->gpu->Cast(this->impl->world, pose, rays, hits, depth);
      this->impl->raySeconds = std::chrono::duration<double>(Clock::now() - synced).count();
      return true;
    }
    catch (const std::exception &e)
    {
      std::cerr << "FLOW CUDA camera unavailable, retrying on Bullet: " << e.what() << '\n';
      this->impl->gpu.reset();
      if (depth) depth->pixels.clear();
    }
  }
  // The world is only read from here on, so slices of the rays can be cast concurrently.
  const auto slice = [&](size_t begin, size_t end) {
      for (size_t i = begin; i < end; ++i)
      {
        const auto to = Vector(pose.Pos() + pose.Rot().RotateVector(rays[i].end));
        hits[i].fraction = this->impl->Fraction(from, to);
        hits[i].point = rays[i].end * hits[i].fraction;
      }
    };
  const size_t workers = std::max<size_t>(1, std::min<size_t>(this->impl->threads, rays.size()));
  std::vector<std::thread> pool;
  for (size_t w = 1; w < workers; ++w)
    pool.emplace_back(slice, rays.size() * w / workers, rays.size() * (w + 1) / workers);
  slice(0, rays.size() / workers);
  for (auto &thread : pool)
    thread.join();
  this->impl->raySeconds = std::chrono::duration<double>(Clock::now() - synced).count();
  return true;
}

bool CastBatch(const gz::sim::EntityComponentManager &ecm, gz::sim::Entity camera,
  const std::vector<gz::sim::components::RayInfo> &rays,
  std::vector<gz::sim::components::RaycastResultInfo> &hits)
{
  BatchCaster caster;
  return caster.Cast(ecm, camera, rays, hits);
}
}  // namespace robot_gpu_camera
