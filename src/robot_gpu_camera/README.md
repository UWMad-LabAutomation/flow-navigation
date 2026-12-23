# FLOW GPU depth camera

`robot_gpu_camera` builds the Gazebo Harmonic system
`robot_gpu_camera::GpuCamera` in `libflow_gpu_camera.so`. The NVIDIA backend
runs pinhole ray intersections in CUDA. Gazebo physics, collision transforms,
ROS bridges and Nav2 still use CPU time.

## Use in the lab

From the workspace root with a working NVIDIA driver and the lab assets installed

```bash
./flow setup-gpu
./flow build robot_navigation
./flow lab
```

Setup places CUDA 12.8 runtime headers and NVRTC in `.venv/camera_gpu` and
builds the camera. A normal build also detects a local CUDA toolkit. No
system Python or graphics settings need changing. Check the launch output
for `FLOW CUDA camera`, the device name and `first frame complete`. GPU
rendering in Gazebo or RViz alone cannot establish CUDA camera use.

| Lab output | CUDA default |
| --- | --- |
| `/camera/depth/image_raw` | 848 × 480 optical Z in metres, `32FC1` |
| `/camera/depth/camera_info` | Same time and optical frame, pixel-centred pinhole intrinsics |
| `/camera/depth/points` | 160 × 90 XYZ in `camera_depth_frame` with X forward, Y left and Z up |
| `/scan` | Level projection of the navigation cloud by `camera_to_scan` |

The lab opens a separate [depth window](../../Progress_Reports/lab_sim_to_real_2026-12-23/depth.png)
with the Gazebo GUI. Hover to read
metres. Q or Esc closes the viewer and `./flow depth` reopens it.
Use `depth_window:=false` for the RViz display or `depth_image:=false`
to omit the image and calibration while keeping the navigation cloud.

The CUDA image and cloud sample the same exposure at 30 Hz in simulation
time. Adjust `camera_fps`, `camera_ray_width` and
`camera_ray_height` for the frame rate and navigation sample grid.
`FLOW_CAMERA_TIMING=1 ./flow lab` reports synchronization and ray times.

## What the camera sees

[BatchRays.cc](src/BatchRays.cc) synchronizes a Bullet collision world at
each physics exposure. [CudaRays.cc](src/CudaRays.cc) builds a bounding
volume hierarchy and launches [Intersections.cu](src/Intersections.cu)
for boxes, spheres, cylinders and mesh triangles. Objects inserted or moved
during a run occlude the background. Visual-only geometry produces no returns.
The world generator replaces the infinite plane with a finite slab at the
same height to avoid false plane returns.

Rays originate at the [URDF mount](../robot_description/README.md), span
90° × 65° and keep the first hit between 0.25 and 6 m of optical depth.
A too-close hit still hides the background. Missing and clipped pixels are
NaN. The camera omits stereo matching errors, noise, reflections, lighting
and transport latency. Thin objects can fall between navigation samples.

## Fallback and verification

`camera_backend:=cpu` selects Bullet. `camera_batch:=false` selects native
Gazebo DART rays, also used outside the lab by default. Both CPU choices
and builds without CUDA default to 80 × 45 at 10 Hz in the lab. A CUDA
failure during a run retries the exposure on Bullet at the configured
navigation resolution and rate. The CPU image uses that same grid with
matching calibration. Unsupported batch geometry switches to native queries.

The isolated check keeps its existing script name. `--gpu` requires a
completed CUDA frame and checks known optical depths, moving occlusion,
clipping, floor rejection and rate. `--batch` selects Bullet.

```bash
source install/setup.bash
python3 src/robot_simulation/scripts/check_cpu_camera.py --gpu
```
