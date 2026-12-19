# FLOW Navigation

ROS 2 Jazzy navigation for the I2RT LinearBot FLOW holonomic base, developed in
Gazebo Harmonic with RViz. The simulation combines **Hybrid A*** or **Omni lattice**
global planning, **MPPI Omni** local control, a CPU approximation of an Orbbec
Gemini 335L depth camera, and wheel/IMU state estimation.

**Current status** — With the local lab-twin import, Gazebo and RViz show the
LinearBot with two folded YAM arms, grippers and lift in a fixed travel pose.
A [short simulated navigation goal](Progress_Reports/lab_twin_2026-12-18/README.md)
passed with the deck-mounted Gemini. Articulation, measured powered-caster
physics, hardware bringup and SLAM remain future work. Long-maze reliability
and full real-time simulation are still open.

**Rail and handoff (2026-12-19, simulation only)** — Navigation now owns the base,
rail and arm posture by default and hands them to manipulation only from a docked
stop. The vertical rail moves in simulation at up to 0.10 m/s with swept-height
clearance checks, and the planner keeps its heading through the tight mill-bench
gap. See [the rail section](src/robot_navigation/README.md#vertical-rail-travel-and-handoff)
and the [evidence](Progress_Reports/rail_travel_2026-12-19/README.md). These checks
were headless; the hardware rail and the unified robot API are not connected.

## Run the simulation

The development environment is Ubuntu 24.04 / WSL2, ROS 2 Jazzy, Gazebo Harmonic
and Python 3.12. Install ROS/Gazebo and the colcon/rosdep tools before using the
commands below. These instructions run on the development PC, not the robot.

For the detailed model, run `python3 src/robot_description/scripts/import_lab_twin.py`
from the workspace root **before building**. It requires authenticated GitHub
CLI read access to the private lab-twin repository, NumPy and SciPy.
The [import instructions](src/robot_description/README.md) explain the local
assets. Without them, the default launch uses simplified geometry.

For a new checkout:

```bash
git clone https://github.com/UWMad-LabAutomation/flow-navigation.git ~/robot_ws
cd ~/robot_ws
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy
# Optional with lab access before building
# python3 src/robot_description/scripts/import_lab_twin.py
colcon build --symlink-install
source install/setup.bash
```

If you already have this checkout, start at `cd ~/robot_ws`. Initialize rosdep
once with `sudo rosdep init` if it has not been configured on the machine.
`requirements.txt` is a snapshot of the development Python environment;
installing it with pip does not install ROS, Gazebo or their system dependencies.
The default CPU camera plugin is built by colcon. The workspace's `colcon.meta`
builds the cloud-to-scan converter in Release mode.

### Rolling mill lab

From a sourced workspace with the private lab assets installed, run

```bash
ros2 launch robot_navigation lab_sim.py
```

This opens Gazebo and RViz, loads the full 2-Hi mill room as a static scene,
initializes AMCL and waits for a **Nav2 Goal**. It defaults to software GL,
Omni planning, a 10 Hz CPU camera and IMU fusion. The map uses 5 cm cells.
The detailed Omni camera profile checks the deck, lift and folded arms at
different heights. See the [simulated turn at the mill](Progress_Reports/height_navigation_2026-12-18/README.md)
for the tested pose and limitations.

For new checkouts, run `python3 src/robot_simulation/scripts/import_lab_scene.py`
before building. See [lab setup and example poses](src/robot_navigation/README.md#rolling-mill-lab)
and [Gazebo test results](Progress_Reports/lab_sim_2026-12-18/README.md).

### Generated maze

Launch a random maze with both interfaces visible:

```bash
ros2 launch robot_navigation maze_navigation_launch.py \
  sensor:=camera camera_backend:=cpu camera_fps:=10 \
  use_imu:=true gui:=true use_rviz:=true
```

The launch prints the generated map/world paths, seed and spawn position.
The maze launch initializes AMCL at the generated spawn with yaw zero.
Wait for navigation and localization to become active in RViz, then use
**Nav2 Goal**. Use **2D Pose Estimate** for manual correction or for a custom
world launched without a known initial pose.

For lateral corridor entry, add `planner:=omni` and set a goal beside the
robot with the goal arrow pointing in the robot's current heading. Both
planners keep the 5 cm grid. See [sideways planning and camera limits](src/robot_navigation/README.md#sideways-corridor-entry).

Add `seed:=42` to reproduce a maze. Stop the previous launch with **Ctrl+C**
before launching another in the same ROS domain. Keep `gui:=true` for world
inspection and obstacle insertion. GPU-capable WSL launches select Mesa D3D12
for the visible interfaces unless an explicit graphics override is supplied.
Navigation, the EKF and CPU camera ray casting remain CPU-based; the physical
robot does not need Gazebo rendering.

## Launch entry points

| Package / launch file | Purpose |
| --- | --- |
| `robot_navigation lab_sim.py` | Static rolling mill lab, matched 5 cm map and automatic localization. Uses Omni planning and software GL by default. |
| `robot_navigation maze_navigation_launch.py` | Generated maze, matching map, Gazebo, CPU camera/scan pipeline, IMU/EKF, AMCL, Nav2 and RViz. Normal interactive simulation. |
| `robot_navigation navigation_launch.py` | Same navigation stack with a supplied matching `world:=...` and `map:=...`. |
| `robot_simulation flow_base_sim.launch.py` | Gazebo base, sensors, bridges and state estimation without Nav2. |
| `robot_state_estimation state_estimation.launch.py` | Standalone wheel/gyro EKF; no Gazebo or camera/base drivers. Defaults to real time. |

For a supplied environment, use absolute paths to a matching world and map:

```bash
ros2 launch robot_navigation navigation_launch.py \
  world:=/absolute/path/to/world.sdf map:=/absolute/path/to/map.yaml \
  sensor:=camera camera_backend:=cpu camera_fps:=10 \
  use_imu:=true gui:=true use_rviz:=true
```

Both navigation launch files include Gazebo. `use_sim_time:=false` alone does
not turn them into physical-robot bringup. There is no complete hardware launch
or `robot_base_bridge` source package in this checkout; `robot_bringup` is a
scaffold.

## How navigation is connected

```text
Gazebo collision geometry -> CPU camera rays -> /camera/depth/points
  -> camera_to_scan -> /scan -> Nav2 obstacle layers and collision monitor
  /scan + static map + scan-time TF -> localization_scan -> /scan_localization

Wheel velocities + camera gyro -> EKF -> /odom and odom -> base_footprint
Saved/generated map + /scan_localization -> AMCL -> map -> odom
Robot description -> robot_state_publisher -> fixed robot/sensor transforms

Hybrid A* or Omni planner -> global path -> MPPI Omni -> velocity smoother
  -> total translation speed limiter -> collision monitor -> /cmd_vel
  -> Gazebo FLOW base
```

The EKF estimates short-term movement. AMCL locates that estimate in the map.
The Gemini 335L gyro has no absolute map position or yaw reference, so it does not
replace AMCL. Only gyro measurements are fused from the IMU; orientation and
linear acceleration are excluded. Each TF relationship has one owner.

Upcoming SLAM integration will need to supply `/map` and `map -> odom`, with
AMCL disabled in that mode. The EKF will retain `odom -> base_footprint`.
Receiving an occupancy map alone does not establish map localization.

### Planner and controller

The [Nav2 configuration](src/robot_navigation/config/nav2_flow_params.yaml)
uses:

- **Smac Hybrid A*** with forward Dubins motion, 72 heading bins, a 0.4 m
  minimum path radius and the rectangular robot footprint by default.
- **Omni planning** with `planner:=omni` checks the padded footprint along a
  direct sidestep and uses the Smac Omni lattice for other routes. The
  [controller overlay](src/robot_navigation/config/nav2_omni.yaml) disables
  forward-facing scoring and sets MPPI forward and lateral limits to 0.20 m/s.
- **MPPI Omni** with 1,000 candidate trajectories and 48 steps of 0.05 s,
  giving a 2.4 s prediction horizon. Default forward and sideways limits
  are 0.63 m/s, reverse is limited to 0.10 m/s, and yaw to 0.8 rad/s.
- A final **0.63 m/s combined translation limit**, including diagonals.
  Obstacles, acceleration limits and goal approach can require slower travel.
- A [forward-travel critic](src/robot_mppi_critics/README.md) that favors facing
  the route on clear paths while permitting lateral avoidance/corrections.
  Recovery keeps obstacle marks, waits and allows a bounded slow backup.
  The height-aware lab profile uses wait and replan only.
  Both costmaps require two consecutive measured free crossings to clear
  a previous scan mark. Hidden marks can persist until observed again.

### Robot geometry and Gemini 335L camera

Use `robot_model:=lab_twin` to require the detailed import or
`robot_model:=simple` for the original box geometry. The default `auto`
selects the import when installed. Both options use the same deck camera.
The detailed base mesh spans about 0.545 × 0.515 m, slightly different from
the supplied 0.54 m square plan. The simulation retains provisional wheel
contacts, aggregate 80 kg mass and drive dynamics. The arms and lift stay fixed.
Outside the height-aware lab profile, Nav2 encloses the complete travel pose with X from -0.28 to +0.34 m and
Y from -0.38 to +0.38 m, plus 0.02 m padding per edge. The locally shortened
arm-base plates span 0.76 m with the original arm positions. The padded
footprint is 0.66 m long and 0.80 m wide. For a previous import, regenerate
with `python3 src/robot_description/scripts/import_lab_twin.py --offline`
before rebuilding so the meshes match these bounds.

Only the forward Gemini 335L provides navigation depth. The D405 models
have no navigation sensors or publishers. Camera
mode uses only camera-derived `/scan`; no LiDAR runs in the default configuration.

| Setting | Default |
| --- | --- |
| Depth field of view | 90 degrees horizontal / 65 degrees vertical |
| Optical depth limits | 0.25-6.0 m, using the manufacturer's ideal range as simulation clipping policy |
| Mount reference | Provisional `(0.3075, 0, 0.3205)` m on the deck, front flush with the carriage |
| Pitch | Auto selects level at this height. The lower view edge meets the floor at X ≈ 0.81 m |
| CPU sampling | 80 x 45 rays; independent of depth image resolution |
| Requested camera rate | 30 Hz simulation time by default; the interactive command above requests 10 Hz |
| Physical/rendered image profile | 1280 x 800 at a requested 30 FPS |

The simplified camera housing is 0.027 x 0.124 x 0.029 m in camera X/Y/Z.
Its nominal centered optical reference is an approximation; the physical left
IR optical center and bracket transform require calibration. Orbbec lists a
wider 0.17-20 m+ working range, with profile-dependent minimum depth; the
chosen clip does not claim that full range. See the [Gemini 335L specifications](https://store.orbbec.com/products/gemini-335l)
and [datasheet](https://www.orbbec.com/wp-content/uploads/2025/06/Gemini-330-series-Datasheet-V1.6.pdf).

CPU rays query current collision geometry, including inserted/moving objects,
and publish synthetic PointCloud2. CPU mode creates no rendered depth sensor,
depth images or CameraInfo. It approximates geometric coverage/occlusion;
sparse rays and ideal surfaces do not reproduce all stereo noise, holes,
lighting effects or thin-object detections.

The converter transforms points into a level scan frame at Z=0.22 m and keeps
points 0.10-1.75 m above the ground for the folded travel pose. Missing
returns remain unknown. One forward camera leaves side/rear blind spots during
holonomic motion.

`camera_z`, camera pose/FOV/range and ray density are adjustable. The simulation
holds the rail and camera with fixed joints; elevator motion and
actuated camera tilt are not modeled. Pose overrides do not resize the fixed
Nav2 footprint; update that footprint if a new camera pose extends beyond
the default envelope. The optional `camera_backend:=render`
uses the separate [local projection correction](src/robot_simulation/README.md#local-projection-correction).
It is unnecessary for CPU sensing or physical Orbbec data. `sensor:=lidar`
is retained only as a legacy simulation option.

## Completed demonstrations

The [December 18 maze test](Progress_Reports/maze_obstacles_2026-12-18/README.md)
recreated two unmapped cylinders in seed 4230490790. The robot passed both
and retained their marks through a separate blocked-corridor recovery.

The [November rail-update report](Progress_Reports/rail_update_2026-11-09/README.md)
records the corrected rail orientation, upright and camera placement. The
[first November 9 model-update report](Progress_Reports/model_update_2026-11-09/README.md)
contains checks of the earlier rail geometry and does not validate this correction.

The figures below are recorded simulation evidence from the previous geometry
and D435i profile. They predate the November 9, 2026 model/camera update and do
not validate its navigation behavior or physical hardware.

| Demonstration | Result | Evidence |
| --- | --- | --- |
| Sideways approach and obstacle clearing | A 5 cm grid, a heading-preserving approach and a moving-box costmap check in Gazebo. | [Test details](Progress_Reports/sideways_2026-12-18/README.md) |
| Hybrid A* start/goal cases | Four planned paths passed interpolated footprint checks in a custom Gazebo obstacle map. Screenshots are actual RViz captures; the robot was not driven from each virtual start. | [Cases and screenshots](Progress_Reports/path_planning_evidence_2026-11-01/README.md) |
| Visible holonomic navigation | Three planning queries and three navigation goals passed with an inserted obstacle. Peak command speed 0.63 m/s, peak lateral command 0.1059 m/s, measured lateral travel 0.488 m. Sole `/scan` publisher: `camera_to_scan`. | [Summary](Progress_Reports/holonomic_navigation_2026-11-01/validation_summary.json), [motion plot](Progress_Reports/holonomic_navigation_2026-11-01/paths_and_navigation.png) |
| IMU/EKF simulation accuracy | Timestamp-matched 24.035 s physics check: maximum EKF position error 9.03 mm and heading error 0.116 degrees. Configured simulation noise, not hardware calibration. | [Accuracy data](Progress_Reports/forward_navigation_2026-10-28/imu_accuracy_summary.json) |
| Visible maze performance | Equivalent wall merging reduced 242 boxes to 126 for one seed; short-window real-time factor improved from about 0.34 to 0.60. | [Measurements](Progress_Reports/gui_rendering_2026-10-28/maze_performance.json) |

![Four Hybrid A* paths shown in RViz](Progress_Reports/path_planning_evidence_2026-11-01/all_paths_rviz.png)

Reproduce the controlled navigation course from a sourced workspace, using a
new output directory and an unused ROS domain:

```bash
python3 src/robot_navigation/scripts/validate_holonomic_navigation.py \
  --output /tmp/flow_navigation_check_new --domain 93 --dynamic-obstacle
```

This checker opens Gazebo and RViz, runs its isolated test and shuts down its
own launch after recording results. The relocated screenshot helper in
`Progress_Reports` contains original session paths/PIDs; use its saved evidence
as the record rather than treating it as the normal navigation launcher.

### Open limitations

- **Long-maze search:** the current 1,000,000-iteration / 5 s Hybrid A* budget
  has been exhausted on long winding mazes. A visually nearby goal may require
  a large detour. Small-room success does not establish arbitrary-maze success.
- **Localization and timing:** The maze supplies AMCL’s initial pose. Map alignment,
  scan freshness and TF timestamps require checking. Startup/reset TF warnings
  are separate from a global planner exhausting its search budget.
- **Throughput:** requested sensor rates and robot speeds use simulation time.
  Visible maze runs on the development PC can be slower than real time.
- **Model fidelity:** chassis height/mass/COM/inertias, caster behavior and
  mounting details need physical measurement. The Gazebo MecanumDrive model
  is an approximation of a powered-caster base.

## Next steps

The supplied base/rail dimensions are incorporated. Remaining geometry and
dynamics work needs further physical measurements and observations; unknown
values remain provisional.

1. **Complete measured robot geometry**
   Measure chassis height, wheel/caster geometry, upright and camera mounts,
   collision clearances and mass/COM. Refine both the URDF and Gazebo SDF using
   justified dimensions and inertias, then inspect them in RViz.
2. **Validate the updated model and physics in Gazebo**
   Compare forward/lateral movement, turning and obstacle clearance with
   observed hardware behavior. Adjust Nav2 footprint and motion limits as
   needed. Deliver a short visible Gazebo demonstration.
3. **Integrate SLAM soon.** Connect the selected mapping/localization pipeline,
   establish `/map` and TF ownership, provide a SLAM launch mode, and validate
   map alignment and navigation/replanning. This can progress alongside
   hardware measurements; no SLAM implementation is marked complete here.
4. **Complete physical bringup and calibration.** Connect real Gemini 335L
   PointCloud2/IMU data, measured sensor/elevator transforms, wheel odometry
   and the FLOW CAN bridge. Validate the real robot before treating simulation
   tuning as hardware calibration. The target sensing contract remains
   Gemini 335L -> Orbbec ROS driver -> PointCloud2 -> camera_to_scan -> `/scan` -> Nav2.
5. **Articulate the lift and YAM arms.** Extend the fixed travel geometry with
   measured geometry, joints,
   collisions and configuration-dependent sensor transforms. Account for the
   arm/rail envelope and mass distribution, then implement navigation and
   manipulation handoff. Navigation controls base vx/vy/yaw; manipulation/VLA
   controls the rail and arms.

The deployment target is Jetson Thor. Keep navigation CPU-oriented so GPU
resources remain available for vision/manipulation and the chosen SLAM system.

## Repository guide

| Location | Contents |
| --- | --- |
| [robot_description](src/robot_description/README.md) | Simplified FLOW Xacro, camera and robot frames |
| [robot_simulation](src/robot_simulation/README.md) | Gazebo world, mazes, sensor configuration, bridges, WSL graphics selection and checks |
| [robot_cpu_camera](src/robot_cpu_camera/README.md) | C++ physics-ray camera plugin |
| [robot_navigation](src/robot_navigation/README.md) | Nav2 parameters, behavior trees, velocity limiter, navigation checker, rail controller, docks and handoff |
| [robot_costmap_plugins](src/robot_costmap_plugins) | Measured-ray obstacle clearing, height-aware checked paths that follow the lift, and heading-holding turns |
| [robot_rail_interfaces](src/robot_rail_interfaces/README.md) | Rail state, motion, dock and navigation/manipulation handoff interfaces |
| [robot_mppi_critics](src/robot_mppi_critics/README.md) | Forward-travel preference for MPPI |
| [robot_state_estimation](src/robot_state_estimation/README.md) | Wheel/gyro EKF configuration, launch and accuracy checks |
| [third_party](src/third_party/README.md) | Vendored pointcloud_to_laserscan 2.0.2 |
| [Progress_Reports](Progress_Reports/robot_navigation_progress_report.txt) | Progress notes, measurements, plots and screenshots |
| [AGENTS.md](AGENTS.md) | Project context, change policy, current status and implementation guidance |

Project packages declare Apache-2.0. The vendored pointcloud_to_laserscan
package retains its upstream BSD license and notices; see its
[LICENSE](src/third_party/pointcloud_to_laserscan/LICENSE).
