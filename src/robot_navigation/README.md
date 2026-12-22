# FLOW base navigation

**Simulation only.** Default lab navigation knows exact mill geometry.
Even the flat generated map comes from that model. Camera mapping and
saved-map navigation better approximate the available observations. A 2D
grid alone provides neither heights nor localization.

Build from the workspace root.

```bash
cd ~/robot_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Source both environments in each terminal. Use one launch per ROS domain.
Profiles use Gazebo, Nav2, RViz and holonomic MPPI.
[Simulation settings](../robot_simulation/README.md) control
mount, FOV, clipping and sampling.

## WSL rendering

The lab and SLAM profiles default to `software_gl:=auto`. On supported WSL
hosts, Gazebo and RViz request Mesa D3D12 unless the shell selects software
rendering or another driver. The maze uses the same automatic selection.
RViz resolves its settings independently, even with `gui:=false`.

| Lab and SLAM option | Effect |
|---|---|
| `software_gl:=auto` | Respect the shell's graphics choices and use D3D12 when available on WSL. |
| `software_gl:=0` | Set `LIBGL_ALWAYS_SOFTWARE=0` to allow automatic selection even if the shell requested software GL. |
| `software_gl:=1` | Remove inherited D3D12 overrides and force software GL for this launch. |

During a single visible launch, run this in a second terminal at the workspace
root to check the driver settings inherited by each GUI.

```bash
python3 src/robot_simulation/scripts/check_wsl_graphics.py
```

The [OpenGL probe](../robot_simulation/README.md#wsl-graphics-diagnostics)
reports its own renderer. GUI environment variables show the requested
driver. The Gemini point cloud still comes from CPU physics rays, and
`camera_to_scan` still produces `/scan`.

If a GUI cannot create a D3D12 context, use the matching software fallback
after the previous launch has exited. Run only one command at a time.

```bash
ros2 launch robot_navigation lab_sim.py software_gl:=1

env -u MESA_LOADER_DRIVER_OVERRIDE -u GALLIUM_DRIVER \
  LIBGL_ALWAYS_SOFTWARE=1 ./flow maze
```

## Rolling mill lab

Complete the [private asset import](../robot_simulation/README.md#rolling-mill-room)
before the [lab launch](launch/lab_sim.py).

```bash
./flow lab
```

Run `./flow lab --show-args` for all defaults. Append overrides to `./flow lab` or
`ros2 launch robot_navigation lab_sim.py`.

| Lab option | Effect |
|---|---|
| Defaults | Expanded lab with one walker and ceilings over the five central rooms. With the detailed robot, the generated map enables Omni, three height bands, rail control and docks |
| `ceiling:=false` | Remove all ceilings and light panels |
| `show_ceiling:=true` | Extend the roof to the entire building |
| `spawn_x:=-2.6 spawn_y:=0.9 spawn_yaw:=-1.5708` | Set the initial pose in metres and radians. These values reproduce the default to four decimal places |
| `robot_model:=auto` | Select the detailed model when available. Use `lab_twin` to require it or `simple` for flat navigation |
| `layers:=false` | Generated map with flat footprint |
| `slam:=true` | Start mapping camera scans with slam_toolbox |
| `map:=$HOME/robot_ws/maps/lab.yaml` | Load an existing camera map and initialize AMCL at the mapping spawn |
| `planner:=hybrid` | Forward Hybrid A* paths with flat footprint |
| `layout:=mse_lab_approx` | Default. The [floor plan](../robot_simulation/layouts/mse_lab_approx.yaml) adds the loop hallway, room 150 and room 142 with a 2 m double door. `layout:=none` restores the original fixed hallway. |
| `hallway:=false` | Close the lab and omit the surrounding layout, overriding `layout` |
| `furnishings:=false` | Hide visual-only furnishings. Equipment in drivable rooms stays visible and solid |
| `shadows:=false` | Turn off the default sun shadows to gain GUI frame rate |
| `people:='x,y,yaw;x,y,yaw'` | Standing people. Default `auto` walks the loop at 0.6 m/s, or places one person past the original hallway with `layout:=none`. Use `people:=none` to disable people. The rolling-mill room is off limits to people. |
| `camera_batch:=false` | Compare against native Gazebo physics rays; same sampling grid, much slower in the detailed room |
| `camera_fps:=10` | Set depth camera frames per simulated second |
| `use_imu:=false` | Use wheel odometry alone |
| `gui:=false` / `use_rviz:=false` | Disable the Gazebo window or RViz independently |
| `full_collisions:=true` | Keep individual collision shapes for small fittings |
| [`software_gl:=auto`](#wsl-rendering) | Select graphics automatically. Use `1` for software GL or `0` to clear a shell software flag. |

Only static lab Omni with the imported model and height layers enables rail
control and docks. Never combine `slam:=true` and `map:=`. Defaults include
`camera_batch:=true camera_fps:=10 use_imu:=true gui:=true use_rviz:=true`.

The [lab controller overlay](config/nav2_lab_omni.yaml) applies only with
height-aware static Omni. It permits 0.45 m/s forward and 0.30 m/s sideways,
and looks five path samples beyond the furthest rollout instead of twelve
to follow lateral steps at corners. MPPI penalizes time within 5 cm of the
padded full-body envelope. This is a preference, not guaranteed clearance.
The hard 2 cm padding, collision checks, acceleration limits, reverse limit
and final combined speed cap still apply. Flat Omni (including SLAM and saved
maps) keeps its 0.20 m/s axis limits. See [timing and route
checks](../../Progress_Reports/lab_motion_2026-12-21/README.md).

Generated lab map and world coordinates coincide. Spawn is (−2.6, 0.9) m,
yaw −π/2 toward the door. The launch checks start clearance and initializes
AMCL. Wait for both RViz indicators to activate. No goal is sent automatically.
Choose a spawn at least 1 m from every standing person and every point of the walking
route. A closer spawn on the route raises `Can not spawn in person's path` before Gazebo starts.
The route remains available for navigation after launch.

For the [recorded goals](../../Progress_Reports/lab_sim_2026-12-18/README.md),
add `hallway:=false spawn_x:=-0.75 spawn_y:=-0.85 spawn_yaw:=1.5708`.
Use **Nav2 Goal** and drag toward +Y (90°). Wait between goals.

| Goal | X (m) | Y (m) |
|---|---:|---:|
| Mill center | 0.00 | −0.85 |
| Drive end | 0.65 | −0.85 |
| Return | −0.75 | −0.85 |

Send the center goal in terminal 2.

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 0.0, y: -0.85}, orientation: {z: 0.70710678, w: 0.70710678}}}}'
```

### Turning between the mill and bench

For a fresh half-turn test, confirm
`Lab height-aware collision checking = True`.

```bash
ros2 launch robot_navigation lab_sim.py hallway:=false spawn_x:=0.615 spawn_y:=-0.822 spawn_yaw:=1.333
```

After activation, use terminal 2.

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 0.615, y: -0.822}, orientation: {z: -0.7859903115, w: 0.6182388133}}}}'
```

AMCL sees the full map. The padded 40 cm square in RViz is the preliminary
2D search footprint. Omni validates complete component rectangles along
paths and turns. MPPI checks predicted poses. The launch generates 5 cm
height masks with 2 cm padding per component. The base and Gemini occupy
the lower band, the mast spans all bands, and the raised rail and folded
arms occupy the upper band. Keep the validated travel posture.

For tight turns, the planner can slide at the starting heading and rotate
where the entire body fits. If lattice and held-heading paths fail, it searches
X/Y/heading with full-body checks, seeking 4 cm spare clearance first.
`Using the full-body fallback route` identifies this path. Planning checks
current rail height without moving it. A rejected path can still have an
alternative. Height-aware recovery waits and replans.

New lethal marks over free cells block every height. Previously occupied
cells retain mapped heights. Objects added on tables can escape detection
outside the live cloud. Keep the aisle clear.

### Open area

Start separately and set a goal at (−1.45, 1.05) m, yaw +90°.

```bash
ros2 launch robot_navigation lab_sim.py hallway:=false spawn_x:=-2.55 spawn_y:=0.55 spawn_yaw:=0.0
```

## Vertical rail travel and handoff

Confirm height checking and `rail control = True` in the log.
`rail_controller`, `mode_manager` and `dock_manager` run in this profile.
Run actions separately in a second terminal in the same domain.

**Heights are beam-top metres above the floor.** `position_m`, `rail_range`
and `/rail/state` use the rail-holder box top. Raised transit is **1.302 m**.
The **0.88 m** example is for manipulation. Model limits are 0.562–1.542 m,
leaving 1 cm at either end. Stroke equals height minus 0.552 m.
Verify the physical reference separately.

```bash
# Set the manipulation height at a clear, stopped pose
ros2 action send_goal /rail/move robot_rail_interfaces/action/MoveRail \
  '{position_m: 0.88}'

# Navigate, check the sweep, set height and request manipulation
ros2 action send_goal /dock_and_prepare robot_rail_interfaces/action/DockAndPrepare \
  '{dock: mill_center, rail_position_m: 0.88, hand_off_to_manipulation: true}' --feedback

# Return control only after confirming the arms are stowed
ros2 service call /robot_mode/handoff robot_rail_interfaces/srv/Handoff \
  '{to: NAVIGATION, arms_stowed: true}'
```

- `NAVIGATION` owns base, rail and posture initially. Handoff requires a named
  dock, stopped base, no active Nav2 goal, idle rail, localization within
  0.15 m and 0.2 rad, and clear full-stroke travel. Unknown clearance blocks
  handoff. In `MANIPULATION` the limiter holds zero and navigation rail
  goals are refused. The caller confirms arm stowage.
- The simulated profile caps speed at 0.10 m/s with provisional 0.05 m/s²
  acceleration. Static geometry, live lethal cells, base motion or tracking
  errors can prevent or stop travel. Collision-monitor bands follow the rail
  and arms. Failed updates block motion.
- [Dock configuration](config/lab_docks.yaml) includes `mill_center`,
  `drive_end`, the feed table placeholder `dock1`, the mill wheel `dock2`
  and Mill 3 `dock3`. Relaunch the lab after editing this file so both managers
  reload it. `rail_range: [low, high]` can restrict the required clearance interval.

With `./flow lab` running and Nav2 ready, use VS Code Run and Debug or Run Task,
or run the corresponding command in a second terminal.

| VS Code shortcut | Command | Destination |
| --- | --- | --- |
| **FLOW: Mill 1 Dock** | `./flow dock1` | Mill feed table placeholder |
| **FLOW: Mill Wheel Dock** | `./flow dock2` | Mill wheel pose captured in Gazebo |
| **FLOW: Mill 3 Dock** | `./flow dock3` | Mill 3 pose captured in Gazebo |

All three shortcuts raise the rail for transit, drive to the dock, recheck clearance
and lower to 0.88 m while staying in navigation mode. The equivalent ROS goal
for Mill 1 uses `.nan` to select the configured height. A numeric override
replaces `rail_height_m`.

```bash
ros2 action send_goal /dock_and_prepare robot_rail_interfaces/action/DockAndPrepare \
  '{dock: dock1, rail_position_m: .nan, hand_off_to_manipulation: false}' --feedback
```

Plain Nav2 goals do **not** raise the rail first. Restore transit with
`/rail/move` or another dock action before departing. The e-stop sign spans
1.37–1.45 m. Higher positions can collide. Hardware requires a velocity adapter.
See [rail results](../../Progress_Reports/rail_travel_2026-12-19/README.md).

## Sideways corridor entry

Maze and custom-map launches default to forward Dubins Hybrid A* with
72 headings and 0.4 m minimum path radius. Select [Omni](config/nav2_omni.yaml)
for planned lateral motion.

```bash
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch robot_navigation maze_navigation_launch.py \
  planner:=omni seed:=4230490790 \
  camera_fps:=10 use_imu:=true gui:=true use_rviz:=true
```

From (−22.5, 22.5) m, set a goal at (−22.5, 20.4) m pointing east.
At the mill’s +90° heading, lateral travel follows world X. Check map
alignment before using scene coordinates in SLAM.

For goals within 5 cm longitudinal offset and 0.05 rad heading error,
the [planner](../robot_costmap_plugins/src/omni_planner.cpp) tests the swept
padded rectangle against lethal and unknown cells, allowing for initial yaw
error. Clear sweeps hold heading. Otherwise Smac Lattice uses 5 cm Omni
primitives and may turn or detour.

The flat travel footprint covers X=−0.28 to +0.34 m and Y=±0.38 m with
[shortened plates](../robot_description/README.md#local-arm-base-span).
Adding 2 cm per edge yields **66 × 80 cm**. Sideways travel puts 66 cm
across the gap. Allow room for grid resolution, rotation and tracking errors.

Omni scores path orientation, disables ForwardTravel, PathAngle and
PreferForward, and limits forward and lateral motion to 0.20 m/s per axis.
Cost weight 2.5 and critical threshold 240 permit overlapping inflation bands.
Every predicted step checks clearance. Use a known clear corridor.
The forward Gemini cannot verify side or rear clearance.
See [sideways tests](../../Progress_Reports/sideways_2026-12-18/README.md).

## Localization, clearance and recovery

[Transit settings](config/nav2_flow_params.yaml) use 1,000 MPPI trajectories,
48 steps of 0.05 s, X limits −0.10 to +0.63 m/s, Y ±0.63 m/s and yaw
±0.8 rad/s. Translation acceleration and deceleration are 0.6 and 1.0 m/s².
The [forward critic](../robot_mppi_critics/README.md) discourages lateral
travel outside 15° and relaxes for known obstructions ahead. The planar
limiter preserves direction, caps combined speed at **0.63 m/s** and stops
on stale or nonfinite commands.

```text
MPPI / recovery -> /cmd_vel_nav -> velocity_smoother -> /cmd_vel_smoothed
  -> planar_velocity_limiter -> /cmd_vel_limited
  -> collision_monitor -> /cmd_vel -> simulated FLOW base
```

The [EKF](../robot_state_estimation/README.md) fuses wheel velocities and gyro,
publishing `/odom` and `odom -> base_footprint`. `use_imu:=false` selects wheel
odometry. AMCL owns `map -> odom` on static maps. Only AMCL uses
`/scan_localization`. At the scan timestamp, TF projects endpoints into
the map. Unknown cells fail. Returns within 0.15 m of occupied cells qualify.
Fewer than eight matches or missing TF after a short wait yield an empty
observation for odometry prediction. Reinitialize if genuine walls stop matching.
Simulation noise assumptions require hardware calibration.

The Gemini projects heights 0.10–1.75 m into `/scan`. Low overhangs can
escape its view. D405s provide no navigation data. Costmaps, RViz and
collision monitoring retain the raw scan. Height-aware monitoring also
checks the cloud.

[ObservedObstacleLayer](../robot_costmap_plugins/src/observed_obstacle_layer.cpp)
requires two consecutive detections and suppresses marks beside mapped
obstacles. This delays new detections and can hide objects within one cell.
Clearing requires two distinct consecutive scans within one second crossing
at least a quarter cell each, excluding the first 25 cm and final 10 cm.
Current hits win. Missing returns, occlusion and elapsed time cannot clear
marks. Rolling windows, resets and footprint clearing can remove cells.

Global and local updates run at 2 and 5 Hz. Default trees check path validity
at 2 Hz, retain observations, wait two seconds before retry and allow a slow
0.30 m backup plus one second of observation before the final retry.
See [maze results](../../Progress_Reports/maze_obstacles_2026-12-18/README.md).

### Imported maps and mazes

Supply a matching world and YAML with a resolvable image path.

```bash
ros2 launch robot_navigation navigation_launch.py \
  world:=/absolute/path/to/world.sdf map:=/absolute/path/to/my_map.yaml
```

In RViz use frame `map`, **2D Pose Estimate** at spawn, then **Nav2 Goal**.
Override the preset with
`rviz_config:=/absolute/path/to/custom.rviz`.

```bash
ros2 launch robot_navigation maze_navigation_launch.py \
  gui:=true use_rviz:=true camera_fps:=10
```

The maze sets AMCL automatically. Its 21 × 21 layout has 2.5 m corridors
and 5 cm cells. Use `seed:=42` to repeat and `output_dir` to override
temporary output. Keep Gazebo and RViz visible for interactive checks.

```bash
ros2 topic echo /scan --once --field header
ros2 topic echo /odom --once
ros2 topic echo /cmd_vel --once
timeout 5 ros2 run tf2_ros tf2_echo map base_link
ros2 action list | grep navigate
```

### Validation

Use an unused domain and fresh output directories.

```bash
python3 src/robot_navigation/scripts/validate_holonomic_navigation.py \
  --output /tmp/flow_holonomic_check --domain 72
```

This checks three plans and three goals, footprint clearance, lateral travel
and speed. Add `--dynamic-obstacle` to insert an obstacle after the first goal.
Gazebo truth supplies evaluation only. Outputs include `results.json`,
`launch.log` and `paths_and_navigation.png`.

```bash
python3 src/robot_navigation/scripts/validate_holonomic_navigation.py \
  --output /tmp/flow_forward_start_check --clear-start
```

The clear-start test measures forward travel and camera coverage over the
first 0.5 m. Both compare EKF and AMCL against interpolated truth. The validator
deactivates Nav2 before stopping clock and TF following a shutdown crash.

## Unknown-lab test (simulation only)

```bash
ros2 launch robot_navigation lab_sim.py slam:=true hallway:=true \
  spawn_x:=-2.6 spawn_y:=0.9 spawn_yaw:=-1.5708
```

Add `layout:=none` for the original 1.5 m hallway with four turns and 1 m openings. Earlier 1 m tests
showed wall contact during rotation with the 1.04 m padded diagonal.
The wider hallway remains unverified. Use short goals in observed space
and watch for unseen carts.

`slam_toolbox` builds a flat grid from camera scans relative to the start.
Scan matching drifted 0.65 m and is disabled. Simulated wheel/gyro odometry
is optimistic. AMCL, height checks, rail and docks are off.

## Map by teleoperation, then navigate on the saved map (simulation only)

Start the SLAM launch above in terminal 1. In terminal 2 use `i` and `,`
for forward/reverse, `j` and `l` to turn, Shift-J/L to slide and `k` to stop.

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p speed:=0.2 -p turn:=0.5 -r cmd_vel:=cmd_vel_nav
```

Save while mapping remains active. Keep `--free 0.196` so unseen cells
stay unknown. Choose a new basename to preserve existing maps.

```bash
mkdir -p ~/robot_ws/maps
ros2 run nav2_map_server map_saver_cli -f ~/robot_ws/maps/lab --free 0.196
```

Stop the mapping launch. Reload with the same layout, spawn and matching filename.

```bash
ros2 launch robot_navigation lab_sim.py map:=$HOME/robot_ws/maps/lab.yaml \
  hallway:=true spawn_x:=-2.6 spawn_y:=0.9 spawn_yaw:=-1.5708
```

`map_server` and AMCL use the flat footprint without heights, rail or docks.
Routes may cross unseen cells.
