// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
#include "RayScene.hh"

using namespace robot_gpu_camera;

__device__ Vec sub(Vec a, Vec b) {return {a.x-b.x, a.y-b.y, a.z-b.z};}
__device__ float dot(Vec a, Vec b) {return a.x*b.x + a.y*b.y + a.z*b.z;}
__device__ Vec cross(Vec a, Vec b)
{
  return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
}

__device__ bool slab(float origin, float delta, float lo, float hi, float &start, float &end)
{
  if (delta == 0.f)
    return lo <= origin && origin <= hi;
  float a = (lo-origin)/delta, b = (hi-origin)/delta;
  start = fmaxf(start, fminf(a, b));
  end = fminf(end, fmaxf(a, b));
  return start <= end;
}

// Parameterize every ray from zero at the optical center to one at the
// far plane. An occluder inside the near plane must still win the hit test.
__device__ float intersect(const Primitive &p, Vec origin, Vec ray, float best)
{
  Vec rel = sub(origin, p.center);
  if (p.kind == Triangle)
  {
    Vec h = cross(ray, p.v);
    float det = dot(p.u, h);
    if (fabsf(det) < 1.e-12f) return best;
    float u = dot(rel, h)/det;
    if (u < 0.f || u > 1.f) return best;
    Vec q = cross(rel, p.u);
    float v = dot(ray, q)/det;
    if (v < 0.f || u+v > 1.f) return best;
    float t = dot(p.v, q)/det;
    return t >= 0.f ? fminf(best, t) : best;
  }
  float a = 0.f, b = best;
  if (p.kind == Box)
  {
    if (slab(dot(rel, p.u), dot(ray, p.u), -p.extent.x, p.extent.x, a, b) &&
        slab(dot(rel, p.v), dot(ray, p.v), -p.extent.y, p.extent.y, a, b) &&
        slab(dot(rel, p.w), dot(ray, p.w), -p.extent.z, p.extent.z, a, b))
      return a;
    return best;
  }
  if (p.kind == Cylinder)
  {
    if (!slab(dot(rel, p.w), dot(ray, p.w), -p.extent.z, p.extent.z, a, b)) return best;
    rel = {dot(rel, p.u), dot(rel, p.v), 0.f};
    ray = {dot(ray, p.u), dot(ray, p.v), 0.f};
  }
  // The cylinder's radial interval is the same quadratic as a sphere in 2-D.
  float A = dot(ray, ray), B = dot(rel, ray), C = dot(rel, rel)-p.extent.x*p.extent.x;
  if (A == 0.f) return C <= 0.f ? a : best;
  float disc = B*B - A*C;
  if (disc < 0.f) return best;
  float root = sqrtf(disc);
  a = fmaxf(a, (-B-root)/A);
  b = fminf(b, (-B+root)/A);
  return a <= b ? a : best;
}

extern "C" __global__ void cast(const Branch *tree, const Primitive *shapes, int size,
  Vec origin, const Vec *rays, int count, float *fractions, Camera camera)
{
  int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= count + camera.width*camera.height) return;
  Vec d;
  if (i < count)
    d = rays[i];
  else
  {
    // Render at the driver resolution without shipping a second ray array
    // over PCIe. The principal point is midway between the central pixels.
    int pixel = i-count;
    float y = (.5f*(camera.width-1) - pixel%camera.width)*camera.invFx;
    float z = (.5f*(camera.height-1) - pixel/camera.width)*camera.invFy;
    d = {camera.forward.x + camera.left.x*y + camera.up.x*z,
         camera.forward.y + camera.left.y*y + camera.up.y*z,
         camera.forward.z + camera.left.z*y + camera.up.z*z};
  }
  float best = 1.000001f;
  for (int j = 0; j < size; )
  {
    const Branch &node = tree[j];
    float a = 0.f, b = best;
    if (slab(origin.x, d.x, node.lo.x, node.hi.x, a, b) &&
        slab(origin.y, d.y, node.lo.y, node.hi.y, a, b) &&
        slab(origin.z, d.z, node.lo.z, node.hi.z, a, b))
    {
      if (node.leaf >= 0) best = intersect(shapes[node.leaf], origin, d, best);
      ++j;
    }
    else
      j = node.next;
  }
  if (i < count)
    fractions[i] = best <= 1.f ? best : -1.f;
  else
    fractions[i] = best <= 1.f && best*camera.far >= camera.near ?
      best*camera.far : __int_as_float(0x7fc00000);
}
