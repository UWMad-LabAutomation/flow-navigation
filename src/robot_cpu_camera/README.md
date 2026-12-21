# FLOW CPU camera

The camera casts pinhole rays against current Gazebo collision geometry.
Moving and newly inserted collisions
occlude other objects. Visuals alone produce no returns. Build from the workspace
root with `./flow build robot_navigation`. Simulation loads the plugin automatically.

The lab uses `camera_batch:=true`: [one Bullet collision world](src/BatchRays.cc)
per exposure, populated from current collision shapes and poses. All pixels
query that snapshot. Boxes, spheres, cylinders and triangle meshes are supported.
Unsupported shapes switch the entire frame and subsequent frames to Gazebo's
native DART/Bullet `RaycastData` queries. Use `camera_batch:=false` to request
that path explicitly; it remains the default outside the lab. The two backends
can differ at mesh edges and grazing hits. Neither uses the occupancy map.
The `bullet` rosdep key supplies `libbullet-dev` on Ubuntu.

## Sampling and frames

The default simulated 80 × 45 grid covers 90° × 65° at 30 Hz in simulation time.
Adjust `camera_ray_width`, `camera_ray_height` and `camera_fps`. Sparse rays
can miss thin objects. Scene complexity and CPU load affect wall-clock rates.
Paused physics and intermediate updates skip ray casting.

Rays start at the [URDF mount](../robot_description/README.md). Only the first
hit counts. Camera-X depth must be 0.25–6 m. Near objects still occlude distant
ones. Missing or clipped samples become XYZ NaNs with `is_dense=false`.
The cloud uses physics timestamps and `camera_depth_frame` (X forward, Y left,
Z up). The bridge converts `gz.msgs.PointCloudPacked` to `PointCloud2`.
`camera_to_scan` handles TF, floor rejection and `/scan` projection.

To avoid false DART plane returns, the generated world substitutes a 0.2 m
slab at the same surface height. Support ends at the visible floor boundary
(100 × 100 m here). Size custom floors accordingly.

Sampling density is independent of the Gemini’s 1280 × 800 profile.
Ray directions pass through pixel centers. Gazebo adjusts the mount for
the model’s wheel-center origin and stamps each capture at its physics
update.

## Validation

```bash
colcon test --packages-select robot_cpu_camera robot_simulation
python3 src/robot_simulation/scripts/check_cpu_camera.py
python3 src/robot_simulation/scripts/check_cpu_camera.py --batch
```

The isolated Gazebo check needs no display. It covers geometry, FOV, frames,
moving obstacles, clipping, occlusion and rate. This ideal model omits stereo
failures, lighting, material effects, noise and USB latency. Physical
[Gemini 335L](https://store.orbbec.com/products/gemini-335l) integration needs
the Orbbec driver and calibrated transforms.
