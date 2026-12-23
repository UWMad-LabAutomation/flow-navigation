// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
// Shared by the host compiler and NVRTC. All coordinates are in world metres.
#pragma once

namespace robot_gpu_camera
{
struct Vec {float x, y, z;};
struct Camera
{
  Vec forward, left, up;
  int width, height;
  float invFx, invFy, near, far;
};
enum Kind : int {Box, Cylinder, Sphere, Triangle};
struct Primitive
{
  Vec center;  // Vertex zero for a triangle.
  Kind kind;
  Vec extent;  // Half widths, or radius and half length.
  Vec u, v, w;  // Local axes, or first two triangle edges.
};

struct Branch
{
  Vec lo;
  int next;  // Skip to this index on a miss (depth-first order).
  Vec hi;
  int leaf;  // Primitive index, -1 for internal nodes.
};
}  // namespace robot_gpu_camera
