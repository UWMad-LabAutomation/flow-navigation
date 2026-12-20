# FLOW base navigation

> **Read first: `lab_sim.py` knows more than the real robot will.** With the
> default `layers:=true`, the height checks and rail clearance use the exact 3D
> geometry of the mill, taken from the lab model. A real 2D SLAM grid has no
> heights. `layers:=false` is closer to reality, but its 2D map is still generated
> from that geometry. The closest to reality is mapping with the camera and
> navigating on your saved map. None of these is validation on hardware.

| Command | What it does |
| --- | --- |
| `ros2 launch robot_navigation lab_sim.py` | Default. Lab and hallway, generated 2D map, Omni, LinearBot model, **height layers, rail control and docks on**. |
| `ros2 launch robot_navigation lab_sim.py layers:=false` | Same map and model, flat footprint only. No exact part heights, rail control or docks. |
| `ros2 launch robot_navigation lab_sim.py slam:=true` | Starts with an empty map and builds a flat 2D grid from the camera while driving. Layers off. |
| `ros2 launch robot_navigation lab_sim.py map:=$HOME/robot_ws/maps/lab.yaml` | Navigates on a grid you saved from `slam:=true`. Layers off. Use the spawn it was mapped from. |
| `ros2 launch robot_navigation lab_sim.py planner:=hybrid` | Forward-facing Hybrid A* instead of Omni. Layers off. |
| `ros2 launch robot_navigation lab_sim.py hallway:=false` | The closed lab, without the hallway. |

To drive and save a map, see [teleoperation mapping](#map-by-teleoperation-then-navigate-on-the-saved-map-simulation-only).

This package starts the simulated FLOW base, camera-only sensing, Nav2 and
RViz. By default Smac Hybrid A* plans global paths and CPU-based MPPI in
**Omni** mode follows them with forward-facing travel and lateral avoidance.
Use `planner:=omni` for planned sideways travel.

All simulation launch files forward camera pose, FOV, clipping and
ray-sampling arguments to Gazebo. The simulated camera
publishes a synthetic point cloud from physics ray casting and `/scan` projected
from height-filtered camera points. No rendered camera sensor runs.
The planned physical pipeline uses the Gemini 335L's Orbbec driver; hardware
bringup is not supplied by these simulation launches. See
[the simulation README](../robot_simulation/README.md) for sensing limitations.

Both costmaps enclose the fixed travel pose, including the folded YAM arms
and deck-mounted Gemini, with X=-0.28 to +0.34 m and Y=±0.38 m.
The imported rail spans about 74.5 cm. The original arm-base edges were
at Y = -40.45 and +40.55 cm, which explained the earlier 82 cm rectangle.
[Locally shortened base plates](../robot_description/README.md#local-arm-base-span)
now end at ±38 cm. Both `footprint_padding` entries in
[nav2_flow_params.yaml](config/nav2_flow_params.yaml) add 2 cm per edge.
The padded envelope measures **66 cm fore-aft × 80 cm across**. Sideways
entry puts the 66 cm dimension across the corridor. Grid cells, heading
error, turning space and tracking error also affect clearance.

Camera returns 0.10 to 1.75 m above ground enter `/scan`. The
D405s supply no navigation data. Nearby overhangs may fall above the low
camera's field of view. The footprint assumes fixed joints. See
[robot_description](../robot_description/README.md) for provisional dimensions.

The controller uses 1000 candidate trajectories over 48 steps of 0.05 s
(a 2.4 s horizon), with full footprint collision checks. Both static-map
obstacles and live camera obstacles feed its local costmap. X/Y velocity limits
are +0.63/-0.10 m/s forward/reverse and +/-0.63 m/s lateral; yaw is
+/-0.8 rad/s, translation acceleration is 0.6 m/s²
and deceleration is 1.0 m/s². PathAngle/PreferForward critics and
path-orientation scoring now favor facing
the route and walking forward. The Twirling weight is 0.5, allowing necessary
heading changes. A workspace MPPI `ForwardTravelCritic` strongly penalizes
predicted lateral travel outside a 15-degree forward cone on a clear path. It
reduces this cost when a known obstacle blocks the front and the robot is facing
its route. Omni sidesteps remain available for avoidance and small corrections;
commands are not clipped sideways after optimization. See
[the critic package](../robot_mppi_critics/README.md) for the exact conditions.
Final goal heading can still require rotation.

The final translation command is capped at **0.63 m/s in any direction**.
Independent X/Y limits alone would allow a 0.89 m/s diagonal, so the
`planar_velocity_limiter` enforces `hypot(vx, vy) <= 0.63` after smoothing and
before collision monitoring. It preserves translation direction and stops on
stale or nonfinite commands. Maximum speed is a ceiling: obstacle clearance,
acceleration, path geometry and goal approach can require slower travel.

```text
MPPI / recovery -> /cmd_vel_nav -> velocity_smoother -> /cmd_vel_smoothed
  -> planar_velocity_limiter -> /cmd_vel_limited
  -> collision_monitor -> /cmd_vel -> simulated FLOW base
```

## Rolling mill lab

For this workspace, after sourcing `install/setup.bash`, run

```bash
ros2 launch robot_navigation lab_sim.py
```

The [lab launch](launch/lab_sim.py) sets `LIBGL_ALWAYS_SOFTWARE=1` for its
processes and defaults to `planner:=omni
camera_fps:=10 use_imu:=true gui:=true use_rviz:=true`. To use the normal
graphics selection instead, pass `software_gl:=0`. The stock maze defaults
are unchanged.

The lab's world origin and Nav2 map coordinates coincide. By default the launch
includes the hallway (`hallway:=true`), starts in open floor at (-2.6, 0.9) m
facing the door (yaw -π/2), uses Omni with the detailed LinearBot model, and
has the height layers, rail control and docks on (`layers:=true`). The older
checks below were run without the hallway; to repeat them add
`hallway:=false`, and unless a command gives its own spawn also
`spawn_x:=-0.75 spawn_y:=-0.85 spawn_yaw:=1.5708`. The lab launch checks the
padded start against the grid and sets AMCL X, Y and yaw
automatically. Wait for both RViz status indicators to become active.
No goal is sent on startup.

Click **Nav2 Goal** in RViz, press at the target, drag the arrow up toward
+Y and release. Try these targets in order. Wait for each goal to finish.

| Target | X (m) | Y (m) | Heading |
| --- | ---: | ---: | ---: |
| Mill center | 0.00 | -0.85 | +90° |
| Drive end | 0.65 | -0.85 | +90° |
| Return | -0.75 | -0.85 | +90° |

For an exact center goal in a second terminal sourced into the same
simulation domain, run

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 0.0, y: -0.85}, orientation: {z: 0.70710678, w: 0.70710678}}}}'
```

### Turning between the mill and bench

With the imported robot, Omni and camera, check the launch log for
`Lab height-aware collision checking = True`. To reproduce the half-turn,
stop the previous simulation and start at the tested position.

```bash
ros2 launch robot_navigation lab_sim.py hallway:=false spawn_x:=0.615 spawn_y:=-0.822 spawn_yaw:=1.333
```

Once Nav2 is active, send this goal in a second sourced terminal.

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 0.615, y: -0.822}, orientation: {z: -0.7859903115, w: 0.6182388133}}}}'
```

The launch generates 5 cm occupancy masks from the imported collision geometry.
The deck and camera use the bottom band up to 0.34 m. The lift is checked in
all bands. The rail and folded arms use the top band from 1.155 to 1.75 m.
Each rectangle has 2 cm padding per side. The fixed raised travel pose is
required. Changing the lift or arm posture requires updating these bounds.

AMCL still sees the full map. The RViz costmap footprint shows the padded
40 cm square used for preliminary 2D search. Omni checks the full set of
rectangles along candidate paths, including turns, and MPPI checks predicted
poses. A rejected path can fail even if a different route exists. Recovery
waits and replans without backing up. The collision monitor also checks the
live Gemini cloud by height. New scan obstacles in previously free cells
block every height. In already occupied cells the planner retains the mapped
height, so a newly added object on a table can be missed outside the live
camera view. The simple model and Hybrid planner use the flat footprint.

When the lattice path would clip the body and holding the heading does not help,
the planner runs a last search over position and heading with the whole body
checked at every move, so it can combine sideways slides and small turns. It
prefers 4 cm of spare clearance and logs `Using the full-body fallback route`.
It does not move the rail; it checks the rail at its current height.

The obstacle layer adds a scan mark to the costmap only after it is seen in two
scans in a row, and ignores marks in the cell beside an obstacle already in the
map. This drops single bad returns from the simulated ray casting and walls
shifted one cell by localization error. A new object therefore appears one
costmap update later, and one within 5 cm of a mapped obstacle is not added. The
collision monitor still reads the unfiltered scan and cloud.

### Open area

For a turn in the open area, stop the previous launch and use the following
start. Then set the RViz goal at (-1.45, 1.05) m with yaw +90°.

```bash
ros2 launch robot_navigation lab_sim.py hallway:=false spawn_x:=-2.55 spawn_y:=0.55 spawn_yaw:=0.0
```

The forward camera can lose the nearby mill inside its near clip and has
side blind spots. Keep the test aisle clear. See the [measured results](../../Progress_Reports/lab_sim_2026-12-18/README.md).
For a new checkout, follow the [one-time private asset import](../robot_simulation/README.md#rolling-mill-room).

## Vertical rail travel and handoff

Needs the lab launch with height-aware checking (`Lab height-aware collision
checking = True; rail control = True` in the log), which is the default. It starts
`rail_controller`, `mode_manager` and `dock_manager`. Run each command below in a
second sourced terminal in the same ROS domain.

```bash
# Move the rail. position_m is the height of the top of the arm-mount beam above the
# floor, in metres (1.302 at the travel pose). Navigation is limited to 0.10 m/s.
ros2 action send_goal /rail/move robot_rail_interfaces/action/MoveRail \
  '{position_m: 0.88}'

# Drive to a dock, check vertical travel, set the rail and hand off to manipulation
ros2 action send_goal /dock_and_prepare robot_rail_interfaces/action/DockAndPrepare \
  '{dock: mill_center, rail_position_m: 0.88, hand_off_to_manipulation: true}' --feedback

# Give the robot back (the caller states the arms are stowed)
ros2 service call /robot_mode/handoff robot_rail_interfaces/srv/Handoff \
  '{to: NAVIGATION, arms_stowed: true}'
```

- **Ownership.** Navigation owns the base, rail and arm posture by default.
  `/robot_mode` reports `NAVIGATION` or `MANIPULATION`. In `MANIPULATION` the
  velocity limiter outputs zero and rail goals from navigation are refused.
  Manipulation is granted only at a dock with the robot stopped, no active Nav2
  goal, an idle rail, localization within 0.15 m and 0.2 rad, and clear
  full-stroke travel.
- **Heights.** `position_m`, the dock `rail_range` and `/rail/state` are the height
  above the floor of the **top of the arm-mount beam**, taken as the top of the
  lab-twin rail-holder box (1.302 m at the travel pose, 0.146 m taller than its
  bottom). The reachable range in the lab model is 0.562 to 1.542 m. Hardware
  adapters work in stroke (metres above the lower limit, as the i2rt driver does):
  stroke = height - 0.552. The reference is the model's box, not a measured
  surface, so confirm it against the real beam before relying on a height.
- **Rail limits.** 0.10 m/s (the elevator maximum with its rails is 0.3 m/s) with a
  provisional 0.05 m/s² ramp. The rail moves in simulation time. Goals are
  rejected within 1 cm of the ends. A move is refused, or stopped part-way, if
  the swept heights meet static lab geometry or a lethal live costmap cell, the
  base moves, or the rail stops following its setpoint.
- **Collision monitor.** The rail, left-arm and right-arm height bands follow the
  lift through dynamic parameter updates. Moves are refused if the monitor
  cannot be updated.
- **dock1 (mill feed table).** `ros2 action send_goal /dock_and_prepare robot_rail_interfaces/action/DockAndPrepare
  '{dock: dock1, rail_position_m: .nan, hand_off_to_manipulation: false}' --feedback` raises the
  rail to the transit height (default the travel pose, beam top 1.302 m, the only height the
  navigation runs were validated at), drives to the dock, re-checks travel at the stop pose and
  lowers the beam top to 0.88 m at 0.10 m/s. A `rail_position_m` in the goal overrides the dock's
  `rail_height_m`. The pose is a placeholder. Plain Nav2 goals from the dock do not raise the rail
  first; send another `/dock_and_prepare` or `/rail/move`. Higher is not automatically safer: the
  e-stop sign sits at 1.37 to 1.45 m.
- **Docks.** [config/lab_docks.yaml](config/lab_docks.yaml) holds `dock1`, `mill_center` and
  `drive_end`. They are the validated navigation goals, not measured
  sample-feeding positions. Add `rail_range: [low, high]` to require less than
  the full stroke to be clear. Replace these poses when the real ones are known.
- **Turns in the mill-bench gap.** The Omni planner holds the start heading while
  sliding and turns only where the whole body has room, so goals near the bench
  plate no longer fail on a turn that sweeps the deck into it.
- **Hardware.** None of this is wired to the I2RT base. The hardware rail takes
  velocity commands in m/s and needs its own adapter.

Results and limits: [Progress_Reports/rail_travel_2026-12-19](../../Progress_Reports/rail_travel_2026-12-19/README.md).

## Sideways corridor entry

The maze and custom-map launches default to `planner:=hybrid` for forward Dubins paths
with 72 heading bins and a 0.4 m minimum path radius. Select the paired
[Omni planner and controller](config/nav2_omni.yaml) at launch for lateral
approaches. For example, after building and sourcing the workspace, run

```bash
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch robot_navigation maze_navigation_launch.py \
  planner:=omni seed:=4230490790 \
  camera_fps:=10 use_imu:=true gui:=true use_rviz:=true
```

For the example above, set a Nav2 goal at (-22.5, 20.4) with the arrow east
(yaw 0), starting from (-22.5, 22.5). At the rolling mill scene's +90°
heading the equivalent sideways direction is along world X. Align the goal
arrow with the robot and verify the coordinate transform into the SLAM map
before using scene coordinates. The mill scene is separate from this maze.

The [planner](../robot_costmap_plugins/src/omni_planner.cpp) first checks
a sideways goal within 5 cm longitudinal offset and 0.05 rad heading error.
It checks the full swept padded rectangle against lethal and unknown cells,
including a margin for the initial yaw error. A clear sweep produces a
constant-heading path. For other goals or a blocked sweep, Smac Lattice
uses Jazzy's 5 cm Omni primitives. It may turn or take a detour. The mode
allows sidesteps and does not enforce a heading lock on every route.
Both costmaps and the maze remain at 0.05 m resolution.

In this mode MPPI scores path orientation with the forward-travel, path-angle
and prefer-forward critics disabled. The forward and lateral MPPI limits are
0.20 m/s per axis. The Omni profile uses cost weight 2.5 and the critical
threshold 240 to allow entry between overlapping inflation bands. It checks
the padded footprint at every predicted step. Goal tolerances are 8 cm and 0.10 rad. These are navigation
tolerances, with no precision docking claim. The forward Gemini cannot see
new obstacles entering from the side. Use a known clear simulated corridor.
See the [simulation results](../../Progress_Reports/sideways_2026-12-18/README.md).

## Localization, clearance and recovery

The maze generator supplies the exact spawn X/Y and yaw zero to AMCL.
Imported maps still require a known starting pose. The
`localization_scan` node projects each return into the static occupancy grid
using TF at the original scan stamp. AMCL alone consumes `/scan_localization`.
The costmaps, collision monitor and RViz keep the original `/scan`.

The filter keeps endpoints within a nominal 0.15 m of occupied map cells and
rejects unknown cells. With fewer than eight matches, or after a short wait
for missing TF, it sends a scan without usable hits. This allows prediction
from odometry and bootstraps AMCL’s first map transform. The additive
`likelihood_field` model and smaller motion noise (alpha1/3=0.0002,
alpha2/4/5=0.00005) assume accurate simulation odometry. Recalibrate on
hardware. A return near a wall may still match it. Large localization errors
can also exclude genuine walls, so check alignment and reinitialize manually
if necessary. Gazebo truth never feeds navigation.

In default transit mode MPPI uses a cost weight of 6.0 for obstacle costs and a lateral sampling
standard deviation of 0.18 m/s. Known obstacles up to 1.90 m ahead can
relax the forward preference. At a center-cell cost of 100, MPPI applies
the critical penalty of 400. This encourages clearance without guaranteeing
a minimum gap. See the [maze test](../../Progress_Reports/maze_obstacles_2026-12-18/README.md).

NavigateToPose checks path validity at 2 Hz and requests a fresh plan after
recovery. Both default trees retain obstacle observations during failures.
They wait two seconds before the first retry and allow a slow 0.30 m backup
and one second of observation before the last retry. After that the goal
fails. The global costmap updates at 2 Hz, the rolling local map at 5 Hz.

Both use [ObservedObstacleLayer](../robot_costmap_plugins/src/observed_obstacle_layer.cpp)
for a single raw scan source. The layer walks actual beam segments through
the grid. Removing a lethal scan mark requires two consecutive observations
with different timestamps, at most one second apart, that traverse at least
a quarter cell each. The first 25 cm and final 10 cm are excluded. Any
current hit in the same cell takes priority. Duplicate scans, missing returns,
occlusion and time alone cannot clear the mark. The static map remains a
separate layer. Normal footprint clearing and map resets still apply.
The local map drops cells outside its window. The global map retains hidden
obstacles, so an unseen moved object may require another viewing angle.
The forward camera cannot verify rear clearance.

The launch defaults to `config/flow_navigation.rviz`. Its view matches the
requested screenshot: **TopDownOrtho**, near clip **0.01**, target frame
**<Fixed Frame>**, scale **18**, angle **-1.5725**, X/Y **0**. The fixed frame
is `map`; the preset shows the robot, map, costmaps, `/scan`, and global path.
Use `rviz_config:=/absolute/path/to/custom.rviz` to override it.

Build and source the workspace:

```bash
cd ~/robot_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

The CPU camera needs only the normal colcon build.

Start navigation with an imported map. The YAML file must reference its image
using a path that is valid from the machine running ROS, and the map should
match the Gazebo environment. `map` is required.

```bash
ros2 launch robot_navigation navigation_launch.py \
  world:=/absolute/path/to/world.sdf map:=/absolute/path/to/my_map.yaml
```

In RViz2:

1. Set **Fixed Frame** to `map`.
2. Click **2D Pose Estimate** and click-drag the robot's actual starting pose.
3. Click **Nav2 Goal** and click-drag a reachable pose.
4. Watch the global and local costmaps, planned path, and the robot move in
   Gazebo.

Useful checks from another terminal:

```bash
source ~/robot_ws/install/setup.bash
ros2 topic echo /scan --once
ros2 topic echo /odom --once
ros2 topic echo /cmd_vel
ros2 run tf2_ros tf2_echo map base_link
ros2 action list | grep navigate
```

The camera point-cloud converter publishes `/scan`, and the simulator consumes
Nav2's final collision-monitored velocity on `/cmd_vel`. By default, the
`robot_state_estimation` EKF fuses wheel velocities and the camera gyro to
publish `/odom` and `odom -> base_footprint`. AMCL still publishes `map -> odom`.
`use_imu:=false` restores raw wheel odometry for comparison. The camera IMU is
transformed into the base frame; gyro, wheel X/Y and wheel yaw rate are fused,
while IMU orientation/acceleration are excluded. See
[state estimation](../robot_state_estimation/README.md) for planned Orbbec IMU wiring.

To generate a fresh maze with matching Gazebo walls and a map for Nav2:

```bash
ros2 launch robot_navigation maze_navigation_launch.py
```

The generator uses a 21 by 21 recursive-backtracking maze, 2.5 m corridors,
and 0.05 m map resolution. This leaves clearance for the FLOW footprint and
Nav2 inflation layer. The maze launch uses Smac Hybrid A* with a large search
budget for the long winding corridors. Use `seed:=42` for a repeatable maze. The generated
`maze_world.sdf`, `maze.yaml`, and `maze.pgm` are written to a unique directory
under `/tmp`, or to the explicitly supplied `output_dir`.
After AMCL and navigation activate, send a Nav2 goal. The maze launch
sets the initial pose automatically.


For interactive use, keep Gazebo and RViz visible and request 10 Hz CPU sensing:

```bash
ros2 launch robot_navigation maze_navigation_launch.py \
  gui:=true use_rviz:=true camera_fps:=10
```

`gui` defaults to true so you can insert obstacles. GPU-capable WSL launches
select Mesa D3D12 for the interfaces automatically, respecting explicit graphics
overrides. This avoids software rendering on the CPU without moving navigation
or CPU ray casting onto the GPU. Physical navigation needs neither Gazebo nor
its graphics renderer.

Reproduce planning and holonomic navigation checks in a separate ROS domain:

```bash
python3 src/robot_navigation/scripts/validate_holonomic_navigation.py \
  --output /tmp/flow_holonomic_check --domain 72
```

Choose an unused domain and a new output directory. Gazebo and RViz remain
visible during this check. The script creates a small
room with matching mapped obstacles, runs three independent start/goal planning
queries and three sequential navigation goals, and checks actual Gazebo motion,
rectangular footprint clearance, nonzero lateral travel and the final speed
limit. AMCL and the camera-only pipeline remain active. Ground truth is used
only to assess results. Outputs include `results.json`, `launch.log`, and
`paths_and_navigation.png` (a measured plot, not an RViz screenshot). This test
does not establish full-maze reliability or safe travel through unseen obstacles.

Add `--dynamic-obstacle` to insert an obstacle after the initial planning
queries and first goal. The saved map is not changed.

Verify clear-path startup, turning and forward motion with:

```bash
python3 src/robot_navigation/scripts/validate_holonomic_navigation.py \
  --output /tmp/flow_forward_start_check --clear-start
```

This course has mapped boundary walls and no interior obstacles. It checks
body-forward distance and whether the first 0.5 m of travel stays in the camera's
forward horizontal field of view. The normal `--dynamic-obstacle` course checks
that the preference still permits obstacle avoidance. Both modes compare EKF
odometry and AMCL map poses against timestamp-interpolated Gazebo truth.


A post-goal collision-monitor shutdown crash was observed with simultaneous
SIGINT; the validator now deactivates Nav2 before stopping clock/TF.

## Unknown-lab test (simulation only)

```bash
ros2 launch robot_navigation lab_sim.py slam:=true hallway:=true \
  spawn_x:=-2.6 spawn_y:=0.9 spawn_yaw:=-1.5708
```

- `hallway:=true` opens the lab door (1 m) into a 1.5 m wide hallway with four
  turns, a 1 m opening at the far end and open floor around the outside.
- `slam:=true` starts with an empty map. `slam_toolbox` builds a flat 2D grid from
  the camera scan. Lab heights, rail control, docks and AMCL are off. The map
  frame is the starting pose.
- Scan matching is off (it drifted 0.65 m), so pose comes from wheel/gyro
  odometry. This is optimistic compared with real SLAM.
- Set goals in steps within or near what has been seen.
- From the default spawn the robot turns into a cart it never saw. Use the spawn
  above.

The 1.5 m width has not been run. Headless runs on 2026-12-19 used a 1.0 m
hallway: the robot touched walls while rotating, and the planner sometimes
rejected its own pose, because its padded diagonal is 1.04 m.

## Map by teleoperation, then navigate on the saved map (simulation only)

Terminal 1, mapping:

```bash
ros2 launch robot_navigation lab_sim.py slam:=true hallway:=true \
  spawn_x:=-2.6 spawn_y:=0.9 spawn_yaw:=-1.5708
```

Terminal 2, drive with the keyboard. `i`/`,` forward and back, `j`/`l` turn,
`J`/`L` (with Shift) slide sideways, `k` stop:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p speed:=0.2 -p turn:=0.5 -r cmd_vel:=cmd_vel_nav
```

When RViz shows the area you want, save it from terminal 2 while the launch is
still running:

```bash
mkdir -p ~/robot_ws/maps
ros2 run nav2_map_server map_saver_cli -f ~/robot_ws/maps/lab --free 0.196
```

Keep `--free 0.196`; the saver's default reloads unseen cells as free.

Stop the launch, then navigate on the saved map with the **same spawn**, because
the map's origin is the mapping run's starting pose:

```bash
ros2 launch robot_navigation lab_sim.py map:=$HOME/robot_ws/maps/lab.yaml \
  hallway:=true spawn_x:=-2.6 spawn_y:=0.9 spawn_yaw:=-1.5708
```

This mode uses `map_server` and AMCL, the flat footprint, and no lab heights,
rail control or docks. Routes may cross cells the camera never saw.

