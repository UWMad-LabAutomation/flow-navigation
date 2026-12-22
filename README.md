# FLOW Navigation

ROS 2 Jazzy navigation for the I2RT LinearBot FLOW holonomic base, simulated in
Gazebo Harmonic with RViz. Combines **Hybrid A\*** or **Omni lattice** global
planning, **MPPI Omni** control, a CPU depth-camera approximation of an Orbbec
Gemini 335L, and wheel/gyro state estimation.

## Status

**Simulation only.** Jetson Thor compute and Raspberry Pi control are targets;
no physical robot has been validated here.

- **Detailed lab:** supports vertical rail travel with folded YAM arms and
  [height-aware docking/handoff](src/robot_navigation/README.md#vertical-rail-travel-and-handoff)
  ([headless rail checks](Progress_Reports/rail_travel_2026-12-19/README.md),
  [visible lab motion checks](Progress_Reports/lab_motion_2026-12-21/README.md)).
- **SLAM mode:** `slam:=true` builds a flat 2D grid via `slam_toolbox` and
  disables height checks, rail control, and docks.
- **Benchmarks & readiness:** see the
  [offline runtime report](Progress_Reports/runtime_2026-12-20/README.md) and
  [hardware readiness report](Progress_Reports/linearbot_readiness_2026-12-19/README.md).

## Quick start

Built for Ubuntu 24.04 / WSL2, ROS 2 Jazzy, Gazebo Harmonic, and Python 3.12 on
a development PC. Use `rosdep` rather than `pip freeze`; `colcon.meta` builds
`pointcloud_to_laserscan` in Release mode.

```bash
git clone https://github.com/UWMad-LabAutomation/flow-navigation.git ~/robot_ws
cd ~/robot_ws
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy
# Optional (requires GitHub CLI access to private lab-twin, NumPy, SciPy):
# python3 src/robot_description/scripts/import_lab_twin.py
# python3 src/robot_simulation/scripts/import_lab_scene.py
colcon build --symlink-install
source install/setup.bash
```

On an existing checkout, start from `cd ~/robot_ws` (run `sudo rosdep init`
once on fresh machines). See [description import notes](src/robot_description/README.md)
for private-model details; without private assets, launches use simplified geometry.

### Shortcuts and debugging

`./flow` wraps `rosdep`, `colcon`, and launches (shared with VS Code tasks via
`Ctrl+Shift+B` and `Terminal → Run Task → FLOW`):

| Command | Purpose |
| --- | --- |
| `./flow check` | Verify system dependencies with `rosdep` |
| `./flow build [pkg]` | Build workspace (or up to one package) with symlink install |
| `./flow test [pkg]` | Test existing build and print verbose failures |
| `./flow debug-build` | Build C++ plugins with debug symbols into `.flow-debug/` |
| `./flow maze [args]` | Launch repeatable maze with Gazebo and RViz (`seed:=42`) |
| `./flow follow [x y z \| stop]` | In a second terminal, chase the robot in the open Gazebo window (camera offset in the robot frame, default `-1.25 0 2.8`; runs until Ctrl+C); also in Run and Debug and Run Task |
| `./flow lab` / `./flow slam` | Launch imported lab with static localization or live mapping |
| `./flow dock1` | **FLOW: Mill 1 Dock** in Run and Debug or Run Task. Once Nav2 is ready in `./flow lab`, send the [dock1 action](src/robot_navigation/README.md#vertical-rail-travel-and-handoff) and display its progress |
| `./flow dock2` | **FLOW: Mill Wheel Dock** in Run and Debug or Run Task. Once Nav2 is ready in `./flow lab`, [dock at the wheel](src/robot_navigation/README.md#vertical-rail-travel-and-handoff) and lower the rail to 0.88 m |
| `./flow dock3` | **FLOW: Mill 3 Dock** in Run and Debug or Run Task. Once Nav2 is ready in `./flow lab`, [dock at Mill 3](src/robot_navigation/README.md#vertical-rail-travel-and-handoff) and lower the rail to 0.88 m |

With multiple Gazebo windows, set `GZ_PARTITION` to select one. Starting or stopping
`./flow follow` only replaces or stops this checkout's helper for that window.

Active-package tasks target the file open under `src/robot_*`. Rebuild after
editing C++, metadata, or new files. Source `install/setup.bash` before manual
`ros2` commands. Agent instructions live in [AGENTS.md](AGENTS.md).

**WSL debugging (`F5` in VS Code):**
- **Maze / Lab / Lab with SLAM:** attaches to the launch script (child nodes run
  independently; stop with **Ctrl+C** before re-launching in the same domain).
- **Python / C++ tests:** debugs the open pytest file or a standalone C++ test
  (`gdb` required; C++ uses `.flow-debug/`).
- **Attach GDB:** run `./flow debug-build` then `FLOW_DEBUG=1 ./flow lab`;
  prefer C++ tests when ptrace restrictions or timeouts block attachment.

## Simulations and launches

### Rolling mill lab

```bash
./flow lab
./flow lab --show-args   # List options without starting the simulation
```

Opens Gazebo and RViz with the 2-Hi mill room inside the expanded building, initializes
AMCL, and waits for a **Nav2 Goal**. By default, only the five central rooms have
ceilings and light panels. The hallways and drivable rooms stay open overhead.
The robot starts at (−2.6, 0.9) m facing the door (yaw −π/2). With the imported travel
model, Omni uses three height bands (0–0.35, 0.35–0.88 and 0.88–2.00 m) and checks
the rail's swept clearance. Other defaults include a 5 cm grid,
5 ms (200 Hz) physics, 10 Hz batched CPU camera (`80 × 45` rays), IMU fusion,
[`software_gl:=auto`](src/robot_navigation/README.md#wsl-rendering) (Mesa D3D12
on supported WSL hosts; pass `software_gl:=1` for software GL), rail control,
docks, and full-body height checks. See
[lab setup and poses](src/robot_navigation/README.md#rolling-mill-lab),
[Gazebo test results](Progress_Reports/lab_sim_2026-12-18/README.md), and
[mill turn notes](Progress_Reports/height_navigation_2026-12-18/README.md).

The lab sits inside an approximate model of the MSE building, drawn from a 2D sketch and
defined in [`mse_lab_approx.yaml`](src/robot_simulation/layouts/mse_lab_approx.yaml): 2.4 m loop
hallways with tile floors, chamfered corners and a V notch, windows with black frames, closed doors,
2 m door frames, a pillar, an open room next to the lab with an S-shaped route, a wire-EDM tank
(a future dock position), vending machines, an extinguisher case, and visual-only furniture in the
sealed rooms. The walls and floors reuse the lab's textures, and shadows are on by default. One
simulated person walks the hallway loop at 0.6 m/s without stopping, keeps out of the mill room, and
is seen by the camera as a moving obstacle (robot-contact behavior is unverified). It is simulation
only. Dimensions are traced from a sketch. The floor has one continuous contact surface.
Navigation follows the floor plan and the angles of the diagonal walls. Keep the robot spawn
at least 1 m from the entire walking route or launch with `people:=none`.

| Argument | Effect |
| --- | --- |
| `ceiling:=false` | Remove all ceilings and light panels |
| `show_ceiling:=true` | Roof the entire building |
| `people:=none` / `shadows:=false` | Disable people / shadows |
| `furnishings:=false` | Hide visual-only furnishings. Solid equipment stays visible in drivable rooms |
| `layout:=none` | The original hallway and lab only |
| `hallway:=false` | Close the lab door and omit the surrounding layout |

See the [lab launch options](src/robot_navigation/README.md#rolling-mill-lab) for navigation,
camera and display settings. The `./flow slam` shortcut uses the same ceiling defaults.

Third-party meshes are from Gazebo Fuel (CC BY 4.0 or CC0). Their authors and licenses are in
[`CREDITS.md`](src/robot_simulation/worlds/props/CREDITS.md), and the other textures are drawn by
scripts in `src/robot_simulation/scripts/`. The private lab-twin assets are never committed.

Run live 2D camera mapping without prior lab knowledge:

```bash
ros2 launch robot_navigation lab_sim.py slam:=true hallway:=true \
  spawn_x:=-2.6 spawn_y:=0.9 spawn_yaw:=-1.5708
```

See [unknown-lab notes](src/robot_navigation/README.md#unknown-lab-test-simulation-only)
and [save/reload workflow](src/robot_navigation/README.md#map-by-teleoperation-then-navigate-on-the-saved-map-simulation-only).

### Generated maze

```bash
ros2 launch robot_navigation maze_navigation_launch.py \
  camera_fps:=10 use_imu:=true gui:=true use_rviz:=true
```

Generates a 1 ms physics world and matching 5 cm map, initializes AMCL at spawn
(`yaw:=0`), and waits for a **Nav2 Goal** (use **2D Pose Estimate** on custom
worlds). Add `seed:=42` for repeatability or `planner:=omni` for
[sideways corridor entry](src/robot_navigation/README.md#sideways-corridor-entry).
Keep one launch per ROS domain. Navigation, EKF, and CPU ray casting stay on CPU.

### Launch entry points

| Entry point | Purpose |
| --- | --- |
| `robot_navigation lab_sim.py` | Imported lab, 5 cm map, Omni + height layers, rail/docks, auto graphics |
| `robot_navigation maze_navigation_launch.py` | Generated maze, map, Gazebo, sensors, EKF, AMCL, Nav2, RViz |
| `robot_navigation navigation_launch.py` | Same stack for explicit absolute `world:=...` and `map:=...` |
| `robot_simulation flow_base_sim.launch.py` | Gazebo base, sensors, bridges, and EKF without Nav2 |
| `robot_state_estimation state_estimation.launch.py` | Standalone wheel/gyro EKF (defaults to real time) |

All navigation launches start Gazebo; `use_sim_time:=false` does not enable hardware:

```bash
ros2 launch robot_navigation navigation_launch.py \
  world:=/absolute/path/to/world.sdf map:=/absolute/path/to/map.yaml \
  camera_fps:=10 use_imu:=true gui:=true use_rviz:=true
```

## Architecture and limits

```text
Gazebo collisions -> CPU camera rays -> /camera/depth/points
  -> camera_to_scan -> /scan -> Nav2 costmaps + collision monitor
  /scan + map + scan-time TF -> localization_scan -> /scan_localization

Wheel velocity + camera gyro -> EKF -> /odom + (odom -> base_footprint)
Map + /scan_localization -> AMCL -> (map -> odom)
URDF -> robot_state_publisher -> fixed robot/sensor frames

Hybrid A* or Omni -> global path -> MPPI Omni -> velocity smoother
  -> planar limiter -> collision monitor -> /cmd_vel -> Gazebo FLOW base
```

Each TF link has one owner (`slam:=true` swaps `map_server` + AMCL for
`slam_toolbox`). The gyro alone has no global map reference, and linear
acceleration/orientation are excluded from the EKF.

### Planner and controller

Configured in [nav2_flow_params.yaml](src/robot_navigation/config/nav2_flow_params.yaml):

- **Planners:** **Smac Hybrid A\*** (Dubins forward curves, 0.4 m min radius)
  by default; `planner:=omni` selects **Omni** (checked sidestep + Smac Omni
  lattice) with [nav2_omni.yaml](src/robot_navigation/config/nav2_omni.yaml)
  (`0.20 m/s` axis caps, forward bias disabled).
- **Lab controller overlay:** static height-aware lab Omni applies
  [nav2_lab_omni.yaml](src/robot_navigation/config/nav2_lab_omni.yaml)
  (`0.45 m/s` forward, `0.30 m/s` lateral, `PathFollowCritic` `5 / 16.0`,
  `HeightCritic` 5 cm soft preference beyond 2 cm padding).
- **Safety chain:** MPPI (`1,000` rollouts × `48 × 0.05 s`) → `velocity_smoother`
  → `planar_velocity_limiter` (`0.63 m/s` combined cap, `0.8 rad/s` yaw,
  `-0.10 m/s` reverse) → `collision_monitor`.
- **Scoring & clearing:** [ForwardTravelCritic](src/robot_mppi_critics/README.md)
  favors facing clear transit routes; recovery waits and replans only in lab
  mode; costmap marks clear only after two consecutive free beam crossings.

### Robot and Gemini 335L

Select geometry via `robot_model:=auto|lab_twin|simple`. Provisional physics
keep the `0.54 m` base / `0.545 × 0.515 m` mesh, `80 kg` chassis assumption,
and Mecanum approximation; folded arms stay fixed except vertical rail travel
in height-aware lab mode. Non-lab Omni/Hybrid pad `X [-0.28, +0.34] m`,
`Y [-0.38, +0.38] m` by `0.02 m` (`0.66 × 0.80 m` envelope; regenerate old
imports via `import_lab_twin.py --offline`). D405 arms carry no nav sensors.

| Setting | Simulation default |
| --- | --- |
| Depth FOV / clip | `90° × 65°`, `0.25–6.0 m` (clip policy vs [335L](https://store.orbbec.com/products/gemini-335l) / [datasheet](https://www.orbbec.com/wp-content/uploads/2025/06/Gemini-330-series-Datasheet-V1.6.pdf)) |
| Mount / pitch | `(0.3075, 0, 0.3205) m`, `0.027 × 0.124 × 0.029 m` box; level (ground hit `X ≈ 0.81 m`) |
| Ray grid / rate | `80 × 45` rays; `30 Hz` default (`10 Hz` + `camera_batch:=true` in lab) |
| Scan projection | Level frame at `Z = 0.22 m`, keeping returns `0.10–1.75 m` above floor |

CPU rays omit stereo noise, lighting effects, and sub-pixel drops, and leave
side/rear blind spots during holonomic motion; missing returns remain unknown.
Update the footprint if relocating the camera outside the envelope.

### Validated checks and open limits

- **Evidence:** [visible lab motion](Progress_Reports/lab_motion_2026-12-21/README.md)
  (doorway `~30.3 s`, `0.82–0.84` RTF, `1.3 cm` tightest doorway buffer),
  [maze obstacle clearing](Progress_Reports/maze_obstacles_2026-12-18/README.md)
  (seed `4230490790`), and [sideways approach](Progress_Reports/sideways_2026-12-18/README.md).
- **Isolated course check:** run on a sourced workspace and unused ROS domain:
  `python3 src/robot_navigation/scripts/validate_holonomic_navigation.py --output /tmp/flow_navigation_check_new --domain 93 --dynamic-obstacle`.
- **Open limits:** Hybrid A\* can hit its `1M`-iteration / `5 s` budget on long
  mazes; AMCL needs accurate startup pose/TF timing; lab simulation stays
  below real time due to per-frame BVH rebuilds (`~52 ms` clock stalls); and
  chassis mass, COM, inertias, and caster behavior remain unmeasured assumptions.

## Repository guide

| Location | Contents |
| --- | --- |
| [robot_bringup](src/robot_bringup) | Hardware bringup scaffold (empty) |
| [robot_description](src/robot_description/README.md) | FLOW Xacro, camera, and robot frames |
| [robot_simulation](src/robot_simulation/README.md) | Gazebo world, mazes, lab scene, sensors, bridges, WSL graphics |
| [robot_cpu_camera](src/robot_cpu_camera/README.md) | C++ Gazebo physics-ray & Bullet batch camera plugin |
| [robot_navigation](src/robot_navigation/README.md) | Nav2 configs, BTs, velocity limiter, rail controller, docks, handoff |
| [robot_costmap_plugins](src/robot_costmap_plugins) | `ObservedObstacleLayer`, height-aware `OmniPlanner`, `HeightCritic` |
| [robot_rail_interfaces](src/robot_rail_interfaces/README.md) | Rail state/motion, dock, and mode handoff interfaces |
| [robot_mppi_critics](src/robot_mppi_critics/README.md) | `ForwardTravelCritic` for MPPI |
| [robot_state_estimation](src/robot_state_estimation/README.md) | Wheel/gyro EKF config, launch, and checks |
| [third_party](src/third_party/README.md) | Vendored `pointcloud_to_laserscan` 2.0.2 ([BSD LICENSE](src/third_party/pointcloud_to_laserscan/LICENSE)) |
| [Progress_Reports](Progress_Reports) | Measurements, logs, plots, and screenshots |
| [AGENTS.md](AGENTS.md) | Agent context, invariants, and working agreement |

Project packages declare Apache-2.0.

## Next steps

1. **Clearance & MPPI safety.** Compute `HeightMap::clearance` in one pass with a distance gradient inside the 5 cm margin (`1.3 cm` doorway buffer is tight under AMCL/camera lag); align MPPI `ay_min` (`-0.6`) with `velocity_smoother` and `bodySearch` margin (`0.05`).
2. **Camera batching.** Cache static Bullet mesh BVHs across exposures in `BatchRays` and cast in `PostUpdate` to remove `~52 ms` `/clock` stalls and 5 ms pose skew.
3. **Rail sync & re-check.** Lock `_sync_monitor` across `RailController` threads, await the startup probe on early `/rail/move`, and re-verify `./flow test`, `check_cpu_camera.py --batch`, doorway, and dock runs.
4. **Hardware bringup.** Separate from Gazebo; enforce measured config (fail on missing fields); build one `FlowBaseClient` sender with timeout zeros, Gemini 335L/IMU driver, Pi wheel odom, `0.10 m/s` velocity rail adapter, and Jetson arm64 builds.
5. **Deployment SLAM & switching.** Integrate cuVSLAM/depth grid (single TF owners, handoff covariance, measured rail heights); switch Hybrid A\* transit and height-checked Omni docking with blind-spot and narrow-hallway stops.
6. **Manipulation.** Bind `/dock_and_prepare` and `/robot_mode/handoff` to the arm API with measured arm collisions, joint feedback, and stability checks.
