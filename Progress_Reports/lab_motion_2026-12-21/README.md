# Visible lab motion · 2026-12-21

**Simulation only.** The same doorway goal took 131.2 s before and 30.5 and
30.2 s after the changes. These are individual WSL2 runs, not guaranteed rates.
Gazebo and RViz were visible. Gazebo's Ogre log reported D3D12 on the NVIDIA
GeForce GTX 1660 SUPER in all three runs.

| Measurement | Before (`98ad473`) | Revised | Repeat |
|---|---:|---:|---:|
| Nav2 result | Succeeded | Succeeded | Succeeded |
| Elapsed, monotonic seconds | 131.20 | 30.48 | 30.24 |
| Simulated seconds observed | 32.08 | 25.60 | 24.71 |
| Simulated time / elapsed time | 0.245 | 0.840 | 0.817 |
| Longest gap between received clock messages | 347 ms | 52 ms | 53 ms |
| 95th percentile gap between odometry messages | 247 ms | 39 ms | 41 ms |
| Distance integrated from odometry | 4.56 m | 4.64 m | 4.64 m |
| Peak combined speed on /cmd_vel | 0.223 m/s | 0.461 m/s | 0.459 m/s |
| Smallest sampled separation beyond padded component | Not sampled | 3.0 cm | 1.3 cm |

## What changed

Before tuning, the ten largest clock gaps started at 100 ms camera
boundaries. The largest successive odometry displacement was only 6.4 mm.
The [camera](../../src/robot_cpu_camera/src/BatchRays.cc) now shares a
Bullet collision snapshot across all 3,600 rays in a frame. It still uses
10 Hz simulated time, first-hit clipping and live collisions. Lab physics
runs at 200 rather than 1,000 Hz, reducing physics, clock and joint-state work.
The target real-time factor is still 1. The result compares the **combined**
changes, not an isolated speedup attributable to any one of them.

The [controller settings](../../src/robot_navigation/config/nav2_lab_omni.yaml)
increase the forward and lateral limits only for static height-aware Omni.
Shorter path lookahead helps with the slide before the door. MPPI prefers
another 5 cm around the padded body. This is a cost, not a minimum distance.
Both final runs took the full-body fallback route without a recovery.
The closest sampled pair was the right folded arm and
`mill_static_collision_919` at the door. A more aggressive intermediate
tuning took 23.1 s but left only 5 mm beyond the padding and was not retained.

## Method and reproduction

With the private assets already installed, run from the workspace root in
an unused ROS domain and Gazebo partition. Start one simulation at a time.

```bash
./flow build robot_navigation
./flow lab
```

After both lifecycle managers activate, in a second sourced terminal on
the same domain, send the same goal from the default spawn (−2.6, 0.9, −π/2):

```bash
source install/setup.bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: -1.75, y: -3.40}, orientation: {z: -0.70710678, w: 0.70710678}}}}'
```

A local action client timed submission through result with a monotonic
clock. It sampled /clock, /odom, /scan and velocity topics using sensor
QoS. Intervals are subscriber arrival times, not GUI frame times. The
time ratio uses the first and last clock samples. Gazebo's dynamic pose
stream was also sampled on the revised runs. For each base pose, compare
each padded rectangle at nominal raised travel height against the static
boxes in the generated height file with overlapping Z. Take the largest
separating-axis gap across the two world and two body axes, then the
minimum across pairs and samples. This is a conservative sampled check,
not continuous contact measurement or a guarantee for other routes.

## Additional checks

- Continuing to (0.40, −3.97, −π/2) succeeded in 11.61 s. With the base
  stopped there, beam-top requests of 0.88 and 1.302 m succeeded at
  0.876 and 1.307 m. A startup race had previously latched a rejection;
  the rail controller now waits for declared monitor height parameters.
- The [closed mill goals](../../src/robot_navigation/README.md#rolling-mill-lab)
  at X = 0, 0.65 and −0.75 m all succeeded (4.11, 4.04 and 7.02 s) with
  `software_gl:=1`. Three earlier closed-room starts encountered a map-server
  response timeout, a missing Gazebo clock and a WSL OpenGL context failure
  respectively. Those attempts are not included in motion timings.
  The subsequent default hallway repeat ran with D3D12.
- Occasional controller/EKF timing warnings and the known RViz indexed-map
  shader warning remain. The clock is smoother but still below real time.
- `./flow check` passed. Package tests passed with no skips: CPU camera 6,
  costmap plugins 22, navigation 66 and simulation 75. Both modes of
  [check_cpu_camera.py](../../src/robot_simulation/scripts/check_cpu_camera.py)
  passed collision-only wall, insertion, movement, occlusion, clipping, rate
  and floor checks. Run with and without `--batch`.
