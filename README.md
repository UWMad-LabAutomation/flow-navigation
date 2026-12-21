# FLOW Navigation

ROS 2 Jazzy navigation for the I2RT LinearBot FLOW holonomic base, developed in
Gazebo Harmonic with RViz. The simulation combines **Hybrid A*** or **Omni lattice**
global planning, **MPPI Omni** local control, a CPU approximation of an Orbbec
Gemini 335L depth camera, and wheel/IMU state estimation.

## Simulation and hardware status

The detailed lab simulation supports a moving rail with folded YAM arms,
[height-aware docking and handoff](src/robot_navigation/README.md#vertical-rail-travel-and-handoff).
The [rail tests](Progress_Reports/rail_travel_2026-12-19/README.md) ran headless.
The alternative `slam:=true` mode tests flat-grid navigation with slam_toolbox.
It disables height-based travel, rail control and docking.

The [offline performance report](Progress_Reports/runtime_2026-12-20/README.md)
compares height checks, AMCL scan filtering and rail clearance on x86-64.

Jetson Thor compute and Raspberry Pi control are deployment targets.
The [readiness report](Progress_Reports/linearbot_readiness_2026-12-19/README.md)
lists missing components including the base bridge, velocity-based rail
adapter, camera driver launch and hardware bringup. No physical robot has
been validated here.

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
# python3 src/robot_simulation/scripts/import_lab_scene.py
colcon build --symlink-install
source install/setup.bash
```

If you already have this checkout, start at `cd ~/robot_ws`. Initialize rosdep
once with `sudo rosdep init` if it has not been configured on the machine.
Use package manifests and rosdep for dependencies. A local pip freeze
cannot reproduce the ROS or Gazebo installation. The workspace's `colcon.meta`
builds the cloud-to-scan converter in Release mode.

### VS Code and terminal shortcuts

Open the workspace root with `code .` from WSL. Install the recommended
extensions in the VS Code window connected to WSL. Use **Ctrl+Shift+B**
for the first build. IntelliSense uses the compiler flags and include paths
in `build/compile_commands.json`. Use **Terminal → Run Task** and type
`FLOW` for the other commands. The same commands work in a terminal.

| Command | Purpose |
| --- | --- |
| `./flow check` | Check system dependencies with rosdep |
| `./flow build` | Build the workspace with symlink install |
| `./flow build robot_navigation` | Build a package and its dependencies |
| `./flow test` | Test the current build and report failures |
| `./flow test robot_navigation` | Run only this package's tests |
| `./flow maze seed:=42` | Start a repeatable maze with Gazebo and RViz |
| `./flow lab` or `./flow slam` | Start the imported lab with static localization or live mapping |

The active-package tasks use the file open under `src/robot_*`. Rebuild
before testing C++ or new files. `./flow` sources ROS for its own process.
For manual `ros2` commands, source `install/setup.bash` in your terminal.
Codex and Claude share [AGENTS.md](AGENTS.md) through the `CLAUDE.md` import.

**Debugging in WSL** — Choose a FLOW profile under **Run and Debug**
and press **F5**.

- **Maze, Lab, Lab with SLAM** run the Python launch process with the
  debugger. Child nodes run independently. Use **Ctrl+C** in the launch
  terminal before starting another simulation in the same ROS domain.
- **Debug active Python test file** runs pytest on the open file. Try a
  breakpoint in `src/robot_navigation/test/test_rail.py`.
- **Debug C++ test** requires GDB in WSL (`sudo apt install gdb`).
  Pick a test such as `robot_costmap_plugins/test_body_search`.
  Its pre-launch task runs `./flow debug-build`, keeping unoptimized
  plugins and tests in `.flow-debug/` separate from the normal build.
- **Attach GDB** is for an existing simulated Nav2 process. Run
  `./flow debug-build`, then `FLOW_DEBUG=1 ./flow lab`. Select the server
  and its matching process. Linux tracing permissions may block attachment.
  Use the C++ test profile to debug without attaching. Pausing a server
  can trigger timeouts. Keep debugging confined to simulation.

### Rolling mill lab

From a sourced workspace with the private lab assets installed, run

```bash
ros2 launch robot_navigation lab_sim.py
```

This opens Gazebo and RViz, loads the full 2-Hi mill room with the 1.5 m hallway,
initializes AMCL and waits for a **Nav2 Goal**. The default
[`software_gl:=auto`](src/robot_navigation/README.md#wsl-rendering) respects
shell overrides and requests Mesa D3D12 for both windows on supported WSL
hosts. Use `software_gl:=1` for software rendering. Defaults include Omni
planning, a 10 Hz CPU camera and IMU fusion. The lab uses a 5 ms physics
step and batches all 80 × 45 rays per exposure. See the [visible motion
checks](Progress_Reports/lab_motion_2026-12-21/README.md) for timing and clearance.
The map uses 5 cm cells.
By default it also runs rail control, docks and the detailed Omni profile that
checks the deck, lift and folded arms at different heights, using exact lab
geometry the real robot will not have. See
[what each command does](src/robot_navigation/README.md). See the [simulated turn at the mill](Progress_Reports/height_navigation_2026-12-18/README.md)
for the tested pose and limitations.

For new checkouts, run `python3 src/robot_simulation/scripts/import_lab_scene.py`
before building. See [lab setup and example poses](src/robot_navigation/README.md#rolling-mill-lab)
and [Gazebo test results](Progress_Reports/lab_sim_2026-12-18/README.md).

To test navigation without prior knowledge of the lab, with the door opened
into a 1.5 m hallway with four turns and a live 2D grid from the camera:

```bash
ros2 launch robot_navigation lab_sim.py slam:=true hallway:=true \
  spawn_x:=-2.6 spawn_y:=0.9 spawn_yaw:=-1.5708
```

See [the test notes](src/robot_navigation/README.md#unknown-lab-test-simulation-only),
and [how to drive, save a map and navigate on it](src/robot_navigation/README.md#map-by-teleoperation-then-navigate-on-the-saved-map-simulation-only).

### Generated maze

Launch a random maze with both interfaces visible:

```bash
ros2 launch robot_navigation maze_navigation_launch.py \
  camera_fps:=10 \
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
| `robot_navigation lab_sim.py` | Static rolling mill lab, matched 5 cm map and automatic localization. Uses Omni planning and automatic graphics selection. |
| `robot_navigation maze_navigation_launch.py` | Generated maze, matching map, Gazebo, CPU camera/scan pipeline, IMU/EKF, AMCL, Nav2 and RViz. Normal interactive simulation. |
| `robot_navigation navigation_launch.py` | Same navigation stack with a supplied matching `world:=...` and `map:=...`. |
| `robot_simulation flow_base_sim.launch.py` | Gazebo base, sensors, bridges and state estimation without Nav2. |
| `robot_state_estimation state_estimation.launch.py` | Standalone wheel/gyro EKF; no Gazebo or camera/base drivers. Defaults to real time. |

For a supplied environment, use absolute paths to a matching world and map:

```bash
ros2 launch robot_navigation navigation_launch.py \
  world:=/absolute/path/to/world.sdf map:=/absolute/path/to/map.yaml \
  camera_fps:=10 \
  use_imu:=true gui:=true use_rviz:=true
```

All three navigation launches include Gazebo. Setting `use_sim_time:=false`
does not enable hardware operation.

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

In simulation, `slam:=true` replaces map_server and AMCL with slam_toolbox
for `/map` and `map → odom`. The EKF retains `odom → base_footprint`.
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
  Only the [height-aware static lab](src/robot_navigation/config/nav2_lab_omni.yaml)
  overrides those to 0.45 m/s forward and 0.30 m/s lateral. It prefers an
  extra 5 cm around each padded component without requiring it in tight spaces.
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
contacts, aggregate 80 kg mass and drive dynamics. The arms stay folded
while the detailed lift can move in the height-aware lab.
Outside the height-aware lab profile, Nav2 encloses the complete travel pose with X from -0.28 to +0.34 m and
Y from -0.38 to +0.38 m, plus 0.02 m padding per edge. The locally shortened
arm-base plates span 0.76 m with the original arm positions. The padded
footprint is 0.66 m long and 0.80 m wide. For a previous import, regenerate
with `python3 src/robot_description/scripts/import_lab_twin.py --offline`
before rebuilding so the meshes match these bounds.

Only the forward Gemini 335L provides navigation depth. The D405 models
have no navigation sensors or publishers. Camera
mode uses only camera-derived `/scan`.

| Setting | Default |
| --- | --- |
| Depth field of view | 90 degrees horizontal / 65 degrees vertical |
| Optical depth limits | 0.25-6.0 m, using the manufacturer's ideal range as simulation clipping policy |
| Mount reference | Provisional `(0.3075, 0, 0.3205)` m on the deck, front flush with the carriage |
| Pitch | Auto selects level at this height. The lower view edge meets the floor at X ≈ 0.81 m |
| CPU sampling | 80 x 45 rays; independent of the real camera's image resolution |
| Requested camera rate | 30 Hz simulation time by default; the interactive command above requests 10 Hz |

The simplified camera housing is 0.027 x 0.124 x 0.029 m in camera X/Y/Z.
Its nominal centered optical reference is an approximation; the physical left
IR optical center and bracket transform require calibration. Orbbec lists a
wider 0.17-20 m+ working range, with profile-dependent minimum depth; the
chosen clip does not claim that full range. See the [Gemini 335L specifications](https://store.orbbec.com/products/gemini-335l)
and [datasheet](https://www.orbbec.com/wp-content/uploads/2025/06/Gemini-330-series-Datasheet-V1.6.pdf).

CPU rays query current collision geometry, including inserted/moving objects,
and publish synthetic PointCloud2. The simulation creates no rendered depth
sensor, depth images or CameraInfo. It approximates geometric coverage/occlusion;
sparse rays and ideal surfaces do not reproduce all stereo noise, holes,
lighting effects or thin-object detections.

The converter transforms points into a level scan frame at Z=0.22 m and keeps
points 0.10-1.75 m above the ground for the folded travel pose. Missing
returns remain unknown. One forward camera leaves side/rear blind spots during
holonomic motion.

`camera_z`, camera pose/FOV/range and ray density are adjustable. The camera
stays fixed to the base during lift motion. Its pitch is set at launch.
Pose overrides leave the Nav2 footprint unchanged. Update the footprint
if the camera extends beyond the default envelope.

## Completed demonstrations

The [December 18 maze test](Progress_Reports/maze_obstacles_2026-12-18/README.md)
recreated two unmapped cylinders in seed 4230490790. The robot passed both
and retained their marks through a separate blocked-corridor recovery.

| Demonstration | Result | Evidence |
| --- | --- | --- |
| Sideways approach and obstacle clearing | A 5 cm grid, a heading-preserving approach and a moving-box costmap check in Gazebo. | [Test details](Progress_Reports/sideways_2026-12-18/README.md) |

Reports from before 2026-12-18 described earlier robot geometry and were
removed; they remain in git history.

Reproduce the controlled navigation course from a sourced workspace, using a
new output directory and an unused ROS domain:

```bash
python3 src/robot_navigation/scripts/validate_holonomic_navigation.py \
  --output /tmp/flow_navigation_check_new --domain 93 --dynamic-obstacle
```

This checker opens Gazebo and RViz, runs its isolated test and shuts down its
own launch after recording results.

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

1. **Hardware bringup.** Separate navigation from Gazebo. Configure measured
   camera and base geometry, limits, frame names and connection settings in
   one place and reject missing values. Integrate the Gemini 335L point cloud
   and IMU, Pi wheel odometry and velocity-based rail control. Preserve one
   command owner and explicitly zero stale commands even if a client resends
   them. Verify arm64 builds. Calibrate sensors, powered-caster dynamics and
   stop behavior before physical use. Keep navigation CPU-oriented.
2. **Deployment SLAM.** Integrate the planned Isaac ROS cuVSLAM and depth-grid
   pipeline with one publisher per TF. Verify Jazzy compatibility, covariance
   for handoff, map alignment and dock coordinates per map. A 2D grid cannot
   supply rail clearance. Require measured heights for rail travel.
3. **Planner switching.** Keep Hybrid A* for transit and Omni around the mill,
   between docks and for sideways travel in passages under 0.80 m where the
   padded footprint fits. Preserve height checks across switches. Test narrow
   doors and moving obstacles in simulation. For a person, stop before
   clearing the hallway toward one end. Retreat direction and blind-spot
   coverage remain unresolved. Do not assume a blind reverse is safe.
4. **Manipulation.** Connect the dock and handoff actions to the unified API
   when available. Add measured arm articulation, collision geometry and
   state feedback. Verify changing clearances, inertia and stability.

## Repository guide

| Location | Contents |
| --- | --- |
| [robot_bringup](src/robot_bringup) | Reserved for hardware bringup, currently empty |
| [robot_description](src/robot_description/README.md) | Simplified FLOW Xacro, camera and robot frames |
| [robot_simulation](src/robot_simulation/README.md) | Gazebo world, mazes, sensor configuration, bridges, WSL graphics selection and checks |
| [robot_cpu_camera](src/robot_cpu_camera/README.md) | C++ physics-ray camera plugin |
| [robot_navigation](src/robot_navigation/README.md) | Nav2 parameters, behavior trees, velocity limiter, navigation checker, rail controller, docks and handoff |
| [robot_costmap_plugins](src/robot_costmap_plugins) | Measured-ray obstacle clearing, height-aware checked paths that follow the lift, and heading-holding turns |
| [robot_rail_interfaces](src/robot_rail_interfaces/README.md) | Rail state, motion, dock and navigation/manipulation handoff interfaces |
| [robot_mppi_critics](src/robot_mppi_critics/README.md) | Forward-travel preference for MPPI |
| [robot_state_estimation](src/robot_state_estimation/README.md) | Wheel/gyro EKF configuration, launch and accuracy checks |
| [third_party](src/third_party/README.md) | Vendored pointcloud_to_laserscan 2.0.2 |
| [Progress_Reports](Progress_Reports) | Test reports, measurements, plots and screenshots |
| [AGENTS.md](AGENTS.md) | Project context, change policy, current status and implementation guidance |

Project packages declare Apache-2.0. The vendored pointcloud_to_laserscan
package retains its upstream BSD license and notices; see its
[LICENSE](src/third_party/pointcloud_to_laserscan/LICENSE).
