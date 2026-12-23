// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#include "CudaRays.hh"
#include "RayScene.hh"
#include "Kernel.hh"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <cuda.h>
#include <nvrtc.h>

namespace robot_gpu_camera
{
namespace
{
Vec V(const btVector3 &v) {return {v.x(), v.y(), v.z()};}

// Rebuild a compact, stackless traversal from this exposure's Bullet shapes.
// Even teleports, inserted objects and moving mesh triangles use the current pose.
struct Scene final : btTriangleCallback
{
  struct Bounds {btVector3 lo, hi; int index;};
  std::vector<Bounds> bounds;
  std::vector<Branch> branches;
  std::vector<Primitive> shapes;
  btTransform pose;

  void Add(const Primitive &shape, btVector3 lo, btVector3 hi)
  {
    const btVector3 pad(1.e-5f, 1.e-5f, 1.e-5f);
    bounds.push_back({lo-pad, hi+pad, static_cast<int>(shapes.size())});
    shapes.push_back(shape);
  }

  void processTriangle(btVector3 *triangle, int, int) override
  {
    const auto a = pose * triangle[0], b = pose * triangle[1], c = pose * triangle[2];
    auto lo = a, hi = a;
    lo.setMin(b); lo.setMin(c);
    hi.setMax(b); hi.setMax(c);
    Add({V(a), Triangle, {}, V(b-a), V(c-a), {}}, lo, hi);
  }

  void Build(int first, int end)
  {
    auto lo = bounds[first].lo, hi = bounds[first].hi;
    for (int i = first + 1; i < end; ++i)
    {
      lo.setMin(bounds[i].lo);
      hi.setMax(bounds[i].hi);
    }
    const int node = branches.size();
    branches.push_back({V(lo), 0, V(hi), -1});
    if (end == first + 1)
      branches[node].leaf = bounds[first].index;
    else
    {
      const int axis = (hi-lo).maxAxis(), mid = first + (end-first)/2;
      std::nth_element(bounds.begin()+first, bounds.begin()+mid, bounds.begin()+end,
        [axis](const Bounds &a, const Bounds &b) {
          return a.lo[axis]+a.hi[axis] < b.lo[axis]+b.hi[axis];
        });
      Build(first, mid);
      Build(mid, end);
    }
    branches[node].next = branches.size();
  }

  void Sync(const btCollisionWorld &world)
  {
    branches.clear();
    bounds.clear();
    shapes.clear();
    for (int i = 0; i < world.getNumCollisionObjects(); ++i)
    {
      const auto *object = world.getCollisionObjectArray()[i];
      pose = object->getWorldTransform();
      const auto *shape = object->getCollisionShape();
      if (shape->getShapeType() == TRIANGLE_MESH_SHAPE_PROXYTYPE)
      {
        const btVector3 limit(BT_LARGE_FLOAT, BT_LARGE_FLOAT, BT_LARGE_FLOAT);
        static_cast<const btBvhTriangleMeshShape *>(shape)->processAllTriangles(this, -limit, limit);
        continue;
      }
      Kind kind;
      Vec extent{};
      if (shape->getShapeType() == BOX_SHAPE_PROXYTYPE)
      {
        kind = Box;
        extent = V(static_cast<const btBoxShape *>(shape)->getHalfExtentsWithMargin());
      }
      else if (shape->getShapeType() == CYLINDER_SHAPE_PROXYTYPE)
      {
        kind = Cylinder;
        extent = V(static_cast<const btCylinderShapeZ *>(shape)->getHalfExtentsWithMargin());
      }
      else if (shape->getShapeType() == SPHERE_SHAPE_PROXYTYPE)
      {
        kind = Sphere;
        extent.x = static_cast<const btSphereShape *>(shape)->getRadius();
      }
      else
        throw std::runtime_error("unsupported shape in camera snapshot");
      btVector3 lo, hi;
      shape->getAabb(pose, lo, hi);
      const auto &r = pose.getBasis();
      Add({V(pose.getOrigin()), kind, extent, V(r.getColumn(0)), V(r.getColumn(1)),
          V(r.getColumn(2))}, lo, hi);
    }
    if (!bounds.empty())
      Build(0, bounds.size());
  }
};

void Check(CUresult result)
{
  if (result != CUDA_SUCCESS)
  {
    const char *message = nullptr;
    cuGetErrorString(result, &message);
    throw std::runtime_error(message ? message : "CUDA driver unavailable");
  }
}

void Check(nvrtcResult result)
{
  if (result != NVRTC_SUCCESS)
    throw std::runtime_error(nvrtcGetErrorString(result));
}

struct Context
{
  explicit Context(CUcontext c) {Check(cuCtxPushCurrent(c));}
  ~Context() {CUcontext old; cuCtxPopCurrent(&old);}
};

struct Buffer
{
  CUdeviceptr pointer{};
  size_t capacity{};
  void Reserve(size_t bytes)
  {
    if (bytes > capacity)
    {
      if (pointer) Check(cuMemFree(pointer));
      pointer = 0;
      Check(cuMemAlloc(&pointer, bytes));
      capacity = bytes;
    }
  }
  template<typename T> void Copy(const std::vector<T> &data)
  {
    if (data.empty()) return;
    const size_t bytes = sizeof(T)*data.size();
    Reserve(bytes);
    Check(cuMemcpyHtoD(pointer, data.data(), bytes));
  }
};

struct Program
{
  nvrtcProgram program{};
  ~Program() {if (program) nvrtcDestroyProgram(&program);}
  std::vector<char> Compile()
  {
    const char *name = "RayScene.hh";
    Check(nvrtcCreateProgram(&program, kernel, "Intersections.cu", 1, &scene, &name));
    const auto status = nvrtcCompileProgram(program, 0, nullptr);
    size_t size = 0;
    if (status != NVRTC_SUCCESS)
    {
      Check(nvrtcGetProgramLogSize(program, &size));
      std::vector<char> log(size);
      Check(nvrtcGetProgramLog(program, log.data()));
      throw std::runtime_error(log.data());
    }
    Check(nvrtcGetPTXSize(program, &size));
    std::vector<char> ptx(size);
    Check(nvrtcGetPTX(program, ptx.data()));
    return ptx;
  }
};

struct Caster final : CudaRays
{
  CUdevice device{};
  CUcontext context{};
  CUmodule module{};
  CUfunction cast{};
  Scene snapshot;
  Buffer tree, shapes, directions, output;
  std::vector<Vec> rays;
  std::vector<float> fractions;
  bool reported{false};

  void Start()
  {
    Check(cuInit(0));
    Check(cuDeviceGet(&device, 0));
    Check(cuDevicePrimaryCtxRetain(&context, device));
    Context current(context);
    Check(cuModuleLoadData(&module, Program().Compile().data()));
    Check(cuModuleGetFunction(&cast, module, "cast"));
  }

  ~Caster() override
  {
    if (!context) return;
    if (cuCtxPushCurrent(context) == CUDA_SUCCESS)
    {
      for (auto *buffer : {&tree, &shapes, &directions, &output})
        if (buffer->pointer) cuMemFree(buffer->pointer);
      if (module) cuModuleUnload(module);
      CUcontext old;
      cuCtxPopCurrent(&old);
    }
    cuDevicePrimaryCtxRelease(device);
  }

  void Cast(const btCollisionWorld &world, const gz::math::Pose3d &camera,
    const std::vector<gz::sim::components::RayInfo> &input,
    std::vector<gz::sim::components::RaycastResultInfo> &hits, DepthOutput *depth) override
  {
    if (input.empty()) return;
    if (!context) Start();
    Context current(context);
    snapshot.Sync(world);
    int size = snapshot.branches.size(), count = input.size();
    tree.Copy(snapshot.branches);
    shapes.Copy(snapshot.shapes);
    rays.resize(count);
    fractions.resize(count);
    const auto vector = [](const gz::math::Vector3d &p) {
        return Vec{float(p.X()), float(p.Y()), float(p.Z())};
      };
    Vec origin = vector(camera.Pos());
    Camera image{};
    if (depth)
    {
      const auto axis = [&](double x, double y, double z) {
          return vector(camera.Rot().RotateVector({x, y, z}) * depth->far);
        };
      image = {axis(1, 0, 0), axis(0, 1, 0), axis(0, 0, 1),
        int(depth->width), int(depth->height),
        float(2*std::tan(depth->hfov/2)/depth->width),
        float(2*std::tan(depth->vfov/2)/depth->height),
        float(depth->near), float(depth->far)};
      depth->pixels.resize(depth->width*depth->height);
    }
    const int total = count + image.width*image.height;
    for (int i = 0; i < count; ++i)
      rays[i] = vector(camera.Rot().RotateVector(input[i].end));
    directions.Copy(rays);
    const size_t bytes = sizeof(float)*count;
    output.Reserve(sizeof(float)*total);
    void *args[] = {&tree.pointer, &shapes.pointer, &size, &origin,
      &directions.pointer, &count, &output.pointer, &image};
    Check(cuLaunchKernel(cast, (total+127)/128, 1, 1, 128, 1, 1, 0, nullptr, args, nullptr));
    Check(cuMemcpyDtoH(fractions.data(), output.pointer, bytes));
    if (depth)
      Check(cuMemcpyDtoH(depth->pixels.data(), output.pointer+bytes,
        sizeof(float)*depth->pixels.size()));
    for (int i = 0; i < count; ++i)
    {
      hits[i].fraction = fractions[i];
      hits[i].point = input[i].end * fractions[i];
    }
    if (!reported)
    {
      char name[128]{};
      Check(cuDeviceGetName(name, sizeof(name), device));
      std::cerr << "FLOW CUDA camera: " << name << ", " << total << " rays, "
                << snapshot.shapes.size() << " primitives, first frame complete\n";
      reported = true;
    }
  }
};
}  // namespace

extern "C" CudaRays *CreateFlowCudaRays() {return new Caster();}
}  // namespace robot_gpu_camera
