# FLOW navigation

ROS 2 Jazzy, Nav2 and Gazebo Harmonic for the I2RT LinearBot FLOW. The
default lab runs the folded robot through the rolling mill, the hallways and
Room 142. **Simulation only.** The Jetson Thor and Raspberry Pi are hardware
targets. All measurements here come from simulation.

<p align="center">
  <a href="Progress_Reports/lab_sim_to_real_2026-12-23/lab.png"><img src="Progress_Reports/lab_sim_to_real_2026-12-23/lab.png" width="61%" alt="Overhead Gazebo view of the default lab, with the mill at lower right, Room 142 on the right and the walker in the lower hallway"></a>
  <a href="Progress_Reports/lab_sim_to_real_2026-12-23/robot.png"><img src="Progress_Reports/lab_sim_to_real_2026-12-23/robot.png" width="36.4%" alt="Folded FLOW in an empty white Gazebo world, with the Gemini 335L on the front edge of the base"></a>
</p>

The overhead view uses `./flow lab` defaults. The white-background view
shows the same raised travel model and its [deck camera](Progress_Reports/lab_sim_to_real_2026-12-23/gemini.png).
Open either image for full resolution.

[Setup](#quick-start) · [Run the lab](#rolling-mill-lab) · [Docking](#docking) ·
[Isaac ROS](#isaac-ros-inputs) · [Simulation results](Progress_Reports/lab_sim_to_real_2026-12-23/results.txt)

## Quick start

Use Ubuntu 24.04 or WSL2 with ROS 2 Jazzy, Gazebo Harmonic and Python 3.12.
Initialize `rosdep` once on a fresh machine with `sudo rosdep init`.

```bash
git clone https://github.com/UWMad-LabAutomation/flow-navigation.git ~/robot_ws
cd ~/robot_ws
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy
```

For the default lab, sign in to GitHub CLI with access to the private
`UWMad-LabAutomation/lab-twin` repository. The [robot](src/robot_description/README.md)
and [scene](src/robot_simulation/README.md#rolling-mill-room) importers need
NumPy and SciPy. Keep the imported assets local.

```bash
python3 src/robot_description/scripts/import_lab_twin.py
python3 src/robot_simulation/scripts/import_lab_scene.py
bash src/robot_bringup/scripts/setup_i2rt.sh
./flow setup-gpu                  # NVIDIA hosts with a working driver
./flow build
./flow lab
```

Already have the earlier mill scene? Run
`python3 src/robot_simulation/scripts/import_lab_scene.py` and
`./flow build robot_simulation` before relaunching. The
[updated mill](src/robot_simulation/README.md#rolling-mill-room) uses the
photo-based table, feed guard and emergency-stop geometry. Dock targets
and the robot model are unchanged.

For a public-assets-only check, skip the private imports and i2rt setup,
run `./flow build` and start `./flow maze seed:=42`. On an existing lab checkout,
`./flow build robot_navigation` rebuilds the changed plugins and dependencies.
The launcher sources ROS. Source `install/setup.bash` for manual ROS commands.

## Simulations and launches

### Rolling mill lab

```bash
./flow lab
```

Wait for localization and navigation to activate in RViz. The robot starts
at (−2.60, 0.90) m facing the lab door. Choose **Nav2 Goal** or run a dock
command in a second terminal. The launch sends no goal on its own.

The [floor plan](src/robot_simulation/layouts/mse_lab_approx.yaml) includes
2.4 m corridors, windows, chamfered walls, a furnished vestibule and the
Room 142 materials lab. The five central rooms have ceilings. Gazebo steps
at 200 Hz and relays the simulation clock at 50 Hz. AMCL starts at the spawn
pose. The default Omni planner checks the body, mast and raised arms against
the model independently of the 5 cm localization grid.

| Lab option | Effect |
| --- | --- |
| `./flow lab --show-args` | List options without starting Gazebo |
| `drive:=mecanum` | Use the earlier Gazebo drive without the i2rt client |
| `robot_model:=auto` | Allow the simple base if the detailed robot is missing. The scene import is still required |
| `full_collisions:=false` | Group small mill fittings to reduce simulation cost |
| `people:=none` or `shadows:=false` | Disable the walker or shadows |
| `ceiling:=false` or `show_ceiling:=true` | Remove all ceilings or roof the whole building |
| `furnishings:=false` | Hide decorative furniture. Solid equipment stays visible |
| `layout:=none` or `hallway:=false` | Use the original hallway or close the mill room |
| `layers:=false` | Use a flat footprint and disable the rail and docks |
| `software_gl:=1` | Use software graphics if WSL cannot initialize OpenGL |
| `clock_rate:=0` | Relay every physics tick |

See [lab options](src/robot_navigation/README.md#rolling-mill-lab),
[WSL diagnostics](src/robot_navigation/README.md#wsl-rendering) and
[Fuel credits](src/robot_simulation/worlds/props/CREDITS.md).

### Docking

With the default lab active, run one command at a time. The same shortcuts
are in VS Code **Run and Debug** and **Run Task**.

| Command | VS Code | Destination |
| --- | --- | --- |
| `./flow dock1` | FLOW: Mill 1 Dock | Mill feed table |
| `./flow dock2` | FLOW: Mill Wheel Dock | Mill wheel |
| `./flow dock3` | FLOW: Mill 3 Dock | Opposite side of the mill |
| `./flow dock4` | **FLOW: Dock 4 EDM** | Center of the wire-EDM tank opening in Room 142 |

Each shortcut checks the full rail sweep, travels with the beam top at
1.302 m, verifies the stop, lowers to 0.88 m and leaves navigation in control.
Use the [handoff service](src/robot_navigation/README.md#vertical-rail-travel-and-handoff)
for manipulation. Plain Nav2 goals do not raise the rail. Dock 4 needs the
expanded layout and access through the north double door.

<p align="center">
  <a href="Progress_Reports/lab_sim_to_real_2026-12-23/dock4.png"><img src="Progress_Reports/lab_sim_to_real_2026-12-23/dock4.png" width="49%" alt="FLOW stopped at the wire-EDM tank in Room 142 with the beam lowered"></a>
  <a href="Progress_Reports/lab_sim_to_real_2026-12-23/depth.png"><img src="Progress_Reports/lab_sim_to_real_2026-12-23/depth.png" width="49%" alt="Live CUDA depth view from the simulated Gemini showing the hallway walker and a range scale in metres"></a>
</p>

*Left, Dock 4 in Room 142. Right, the simulated Gemini sees the hallway walker.*

### Robot and Gemini 335L

`./flow lab` opens a metric depth window. Hover for optical depth in metres.
Black pixels have no return. Q or Esc closes the viewer. Run `./flow depth`
to reopen it, use `depth_window:=false` for RViz or `depth_image:=false` to
keep only navigation sensing.

| Depth setting | Simulation |
| --- | --- |
| CUDA lab | 848 × 480 depth and a separate 160 × 90 navigation cloud at 30 simulated Hz |
| CPU lab | `camera_backend:=cpu` selects 80 × 45 Bullet rays at 10 Hz |
| Mount | (0.3075, 0, 0.3205) m, level on the deck. The D405s serve manipulation |
| Field of view and clip | 90° × 65°, 0.25–6.0 m |
| Scan projection | Level frame at 0.22 m, keeping points 0.10–1.75 m above the floor |

Look for `FLOW CUDA camera` and `first frame complete` in Gazebo's output.
The [camera plugin](src/robot_gpu_camera/README.md) computes first hits on
collision geometry. Physics, ROS transport and Nav2 still use CPU time.
The model omits stereo noise, glare and USB latency. The camera cannot see
the sides, rear or some low objects close to the base.

The walker retraces one straight lane at up to 0.6 m/s and waits before
overtaking. The robot uses depth returns to track compact obstacles, slows
and favors the opposite side when two known walls leave room. It can wait.
This heuristic cannot identify a person. Keep the spawn at least 1 m from
the walking route.

### FLOW swerve drive

The lab defaults to `drive:=swerve swerve_profile:=shipped_launch`.
[setup_i2rt.sh](src/robot_bringup/scripts/setup_i2rt.sh) installs the
[pinned i2rt client](https://github.com/i2rt-robotics/i2rt/commit/4d4c8e33324078a65211ec181ff93b54d2da5e93)
and simulator dependencies. It needs Git, Python 3.12 venv and development
headers, a C++ compiler and CMake.

```bash
bash src/robot_bringup/scripts/setup_i2rt.sh
./flow lab
```

Leave the isolated Python environments deactivated in ROS terminals.
Only one emulator can bind `127.0.0.1:11323`. Restart the launch to clear a
latched `/flow_base/fault`. The emulator limits the requested motion before
Gazebo applies it through an approximate Mecanum contact model. The Pi
revision, caster dynamics, mass, center of mass and inertias remain unverified.

### Isaac ROS inputs

Run the teammate's `vslam_record.launch.py` separately. Source its Isaac ROS
overlay with `nvblox_msgs` and use the same ROS domain for FLOW. Keep this
domain separate from Gazebo and leave drive clients disconnected.

```bash
./flow isaac
# For replay with the teammate's pipeline and a bag providing /clock
./flow isaac use_sim_time:=true
```

The [topic and TF contract](src/robot_navigation/README.md#isaac-ros-inputs)
covers depth, the live nvblox distance slice and visual odometry. The EKF
publishes `/odom`. By default cuVSLAM retains its TF broadcaster. This launch
can publish Nav2 commands but starts no motor sender, Gazebo, rail or docks.

The teammate’s nvblox slice and the default `./flow lab` localization grid
both use 5 cm cells and a 0.10–1.80 m obstacle height range. Compare recorded
walls, doorways and equipment against the simulation to check alignment and
coverage. The lab also uses known 3D geometry for body and rail clearance.
The live 2D slice loses that height detail. A future Isaac integration could
use nvblox’s 3D reconstruction to check the full rail stroke at each dock,
keeping motion blocked wherever clearance is unknown.

### Generated maze

```bash
./flow maze seed:=42
./flow maze planner:=omni seed:=42
```

Run one launch at a time. Each maze gets matching geometry and localization
data, 1 ms physics, native depth rays at 10 Hz and AMCL initialized at spawn.
Use `planner:=omni` for [sideways entry](src/robot_navigation/README.md#sideways-corridor-entry).
The default maze planner is Hybrid A*.

### Launch entry points

| Launch file | Purpose |
| --- | --- |
| `robot_navigation lab_sim.py` | Detailed lab, camera, navigation, rail and docks |
| `robot_navigation maze_navigation_launch.py` | Procedural maze and navigation |
| `robot_navigation navigation_launch.py` | Shared Nav2 launch for a custom world |
| `robot_simulation flow_base_sim.launch.py` | Gazebo, sensors, bridges and EKF without Nav2 |
| `robot_state_estimation state_estimation.launch.py` | Standalone wheel and gyro EKF |
| `robot_navigation isaac_navigation.launch.py` | Consume the teammate's Isaac topics |

`./flow slam` is an experimental live `slam_toolbox` run with Mecanum.
`./flow lab slam:=true` uses the detailed swerve setup. Both disable AMCL,
height checks, rail and docks. Treat geometry from the limited camera view
as provisional.

## Architecture and limits

```text
Gazebo collisions → robot_gpu_camera → /camera/depth/points
  → camera_to_scan → /scan → Nav2 costmaps and collision monitor
Wheel velocity + camera gyro → EKF → /odom and odom → base_footprint
Filtered /scan_localization → AMCL → map → odom

Planner → MPPI Omni → velocity smoother → planar limiter
  → collision monitor → /cmd_vel → simulated drive
```

Use one TF publisher per edge. For `localization:=external`, supply
`map → odom` and stamped covariance on `/localization_pose` for handoff.
The external owner replaces AMCL and its scan filter.

### Planner and controller

- The [lab overlay](src/robot_navigation/config/nav2_lab_omni.yaml) permits
  0.40 m/s forward, 0.30 m/s sideways and 0.05 m/s reverse. Lab and Isaac
  cap combined translation at 0.45 m/s and yaw at 0.8 rad/s. The workspace
  upper bound is 0.63 m/s.
- Outside the mill and door zones, the [lab transit critic](src/robot_mppi_critics/README.md)
  favors commands within the 0.05 m/s lateral cap. The limiter still checks
  each command. In tight spaces, a larger sideways request stops translation
  until the scene has stayed still for 1.5 s. Empty scans reset the wait.
- `HeightCritic` checks the folded body with 2 cm padding, a 3 cm predicted
  reserve and a clearance cost out to 5 cm. It permits escape from a smaller
  starting gap. Actual clearance depends on localization and tracking.
- The 0.54 m base and the folded travel envelope are different. Flat
  navigation pads the latter to 0.66 × 0.80 m. Two confirming beam crossings
  clear observed obstacles. Missing returns never prove free space.

### Validated checks and open limits

The [current report](Progress_Reports/lab_sim_to_real_2026-12-23/results.txt)
records the CUDA checks, doorway round trip, walker pass, four docks, drive
fault tests and synthetic Isaac inputs. With a similar walker start, the
Dock 4 trip took 124 simulated seconds (216 wall seconds) after the corridor
fix, down from 222 simulated seconds (398 wall seconds). These are individual
runs. The robot can still travel blind in reverse, and Hybrid A* can exhaust
its search budget on long mazes.

## Shortcuts and debugging

| Command | Purpose |
| --- | --- |
| `./flow check` | Check system dependencies with rosdep |
| `./flow build [package]` | Symlink build of the workspace or one package and its dependencies |
| `./flow test [package]` | Test an existing build and report failures |
| `./flow debug-build` | Build C++ plugins and tests with symbols in `.flow-debug/` |
| `./flow follow [x y z]` | Follow the robot in Gazebo. The default camera offset is (−1.25, 0, 2.8) m |
| `./flow follow stop` | End the follow helper for that window |

VS Code **Run Task** uses the same commands. Rebuild C++, package metadata
and new installed files. F5 launch profiles debug the launch script.
For C++ use GDB on a test or start `FLOW_DEBUG=1 ./flow lab` after a debug
build. Use one launch per ROS domain and select Gazebo with `GZ_PARTITION`.

## Repository guide

| Location | Contents |
| --- | --- |
| [robot_bringup](src/robot_bringup) | Simulation bridge, isolated i2rt sender, watchdogs, config checks and rail velocity adapter |
| [robot_description](src/robot_description/README.md) | FLOW Xacro, camera, and robot frames |
| [robot_simulation](src/robot_simulation/README.md) | Gazebo world, mazes, lab scene, sensors, bridges, WSL graphics |
| [robot_clock_relay](src/robot_clock_relay) | Optional C++ simulation clock relay |
| [robot_gpu_camera](src/robot_gpu_camera/README.md) | CUDA depth image, navigation cloud and Bullet/Gazebo fallbacks |
| [robot_navigation](src/robot_navigation/README.md) | Nav2 configs, BTs, velocity limiter, rail controller, docks, handoff |
| [robot_costmap_plugins](src/robot_costmap_plugins) | Obstacle and pedestrian layers, Omni planner, height and passing critics |
| [robot_rail_interfaces](src/robot_rail_interfaces/README.md) | Rail state/motion, dock, and mode handoff interfaces |
| [robot_mppi_critics](src/robot_mppi_critics/README.md) | MPPI forward travel and lateral velocity scoring |
| [robot_state_estimation](src/robot_state_estimation/README.md) | Wheel/gyro EKF config, launch, and checks |
| [third_party](src/third_party/README.md) | Vendored `pointcloud_to_laserscan` 2.0.2 ([BSD LICENSE](src/third_party/pointcloud_to_laserscan/LICENSE)) |
| [Progress_Reports](Progress_Reports) | Current simulation evidence and screenshots |
| [AGENTS.md](AGENTS.md) | Agent context, invariants, and working agreement |

Project packages declare Apache-2.0.

## Next steps

1. Repeat doorway and walker passes with pose offsets, partial views and narrow clearances. Keep the padded-body minimum and time in reverse.
2. Compare the ideal depth stream against recorded Gemini frames, including dropouts, timestamps and optical calibration.
3. **Rail and docking.** Repeat early rail requests, cancellation, docking and handoff with the monitor acknowledgment and costmap freshness checks.
4. **Hardware bringup.** Confirm the Pi revision, measure configuration, validate native Jetson builds and integrate the Gemini 335L/IMU and Pi odometry. The current sender is loopback-only.
5. Replay the teammate’s bags through Isaac ROS. Check TF ownership, alignment and map timing before registering any dock in that frame.
6. **Manipulation.** Bind `/dock_and_prepare` and `/robot_mode/handoff` to the arm API with measured arm collisions, joint feedback, and stability checks.
