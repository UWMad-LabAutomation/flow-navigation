# robot_simulation

Gazebo Harmonic’s `MecanumDrive` approximates the powered-caster FLOW base.
It accepts forward, lateral and yaw commands. Wheel contacts at X/Y=±0.19 m
use 0.08 m radius and anisotropic friction. Mass (80 kg), inertia, height and
center of mass remain provisional.

`robot_model:=auto` selects the [imported robot](../robot_description/README.md)
when installed. `lab_twin` requires it. `simple` uses the original box model.
The imported geometry includes folded arms, grippers and passive D405s.
The [Gemini housing and shelf](../../Progress_Reports/lab_sim_to_real_2026-12-23/robot.png)
are visual-only to avoid self-hits. The default lab uses the
[swerve emulator](../../README.md#flow-swerve-drive) upstream of the contact
model. The maze and `./flow slam` use the direct Mecanum path.

In swerve mode, the [base bridge](../robot_bringup/robot_bringup/flow_base_bridge.py)
reads `/cmd_vel` and uses one isolated i2rt sender on loopback. The emulator
publishes `/swerve/achieved` for Gazebo. The bridge publishes feedback on
`/wheel/odometry/raw` for state estimation. Only the direct Mecanum path
bridges `/cmd_vel` straight to Gazebo.

The [swerve configuration](config/swerve.yaml) distinguishes the shipped
launch limits (`swerve_profile:=shipped_launch`) from the Python class
defaults (`swerve_profile:=class_defaults`). The [pin check](scripts/check_swerve_pin.py)
compares both profiles and odometry integration with the pinned source.

## Launch

Build from the workspace root so `colcon.meta` optimizes the BSD
[scan converter](../third_party/README.md). This also builds the camera plugin.

```bash
cd ~/robot_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to robot_navigation
```

```bash
source /opt/ros/jazzy/setup.bash
source ~/robot_ws/install/setup.bash
ros2 launch robot_simulation flow_base_sim.launch.py
```

The launch bridges `/clock`, `/cmd_vel` and sensor data. The robot description
supplies `base_footprint -> base_link`. Each launch creates a Gazebo partition
unless `GZ_PARTITION` is set. For external `gz` commands, export the same
partition in both terminals before launching. Keep interactive tests visible.
Use one launch per ROS domain.
Gazebo partitions alone cannot isolate ROS topics.

## WSL graphics diagnostics

Run these independent checks from the workspace root in a WSLg terminal.
They need no ROS setup and start no simulation. Each `env` override lasts
for one command.

```bash
# Current shell
python3 src/robot_simulation/scripts/check_wsl_graphics.py

# Request Mesa D3D12
env -u LIBGL_ALWAYS_SOFTWARE \
  MESA_LOADER_DRIVER_OVERRIDE=d3d12 GALLIUM_DRIVER=d3d12 \
  python3 src/robot_simulation/scripts/check_wsl_graphics.py

# Force software rendering
env -u MESA_LOADER_DRIVER_OVERRIDE -u GALLIUM_DRIVER \
  LIBGL_ALWAYS_SOFTWARE=1 \
  python3 src/robot_simulation/scripts/check_wsl_graphics.py
```

Read the report in three parts.

1. **Host.** The WSL kernel, `/dev/dxg` and Mesa D3D12 driver file indicate
   whether the prerequisites for automatic selection are visible.
2. **OpenGL probe.** The script tries `glxinfo -B` (mesa-utils), then
   `qtdiag` if GLX is unavailable or gives no renderer. Both use the shell's
   settings. Check the vendor and renderer together. The [current lab
   run](../../Progress_Reports/lab_sim_to_real_2026-12-23/results.txt) used
   D3D12 on the GTX 1660 SUPER. A missing tool or inaccessible display can leave the result
   `unknown`. A successful script exit alone says nothing about acceleration.
3. **Running processes.** With one visible launch in the ROS domain, repeat
   the first command in a second terminal. Check the RViz and Gazebo **GUI**
   PIDs separately. `Inherited D3D12 overrides` counts the two driver variables
   set to `d3d12` in each process's initial environment. Check
   `LIBGL_ALWAYS_SOFTWARE` too. The shell probe and the GUI can differ.
   Only each application's own GL context can confirm its renderer.

On supported WSL hosts, automatic selection completes a single `d3d12`
driver override with its missing partner. The launch scopes these changes
to the Gazebo simulation process group and RViz. The standalone probe
uses your shell unchanged. See the [lab graphics options](../robot_navigation/README.md#wsl-rendering)
for explicit software fallback and shell override handling.

The [Gemini simulator](../robot_gpu_camera/README.md) selects CUDA independently
of the GUI renderer. Use `check_cpu_camera.py --gpu` to verify GPU intersections.
`./flow lab` opens a depth window. `./flow depth` reconnects after closing it.

## Rolling mill room

Authenticate GitHub CLI for private `lab-twin` read access. Skip the first
import if the robot is installed or you only need the simple fallback.

```bash
cd ~/robot_ws
source /opt/ros/jazzy/setup.bash
python3 src/robot_description/scripts/import_lab_twin.py
python3 src/robot_simulation/scripts/import_lab_scene.py
colcon build --symlink-install
source install/setup.bash
ros2 launch robot_navigation lab_sim.py
```

The [scene importer](scripts/import_lab_scene.py) pins
[`lab-twin` commit `4e20b73c`](https://github.com/UWMad-LabAutomation/lab-twin/commit/4e20b73ce0adc690e4419d728e9b3e34053fc6c9)
from `rolling-mill-v1-replay`. The 2-Hi table top is 1.076325 m above the
floor. The table step, feed guard and emergency-stop bars follow the new
photo measurements. The robot model and dock targets remain independent
of the manipulation replay poses.

To upgrade from `2ab0d5c2`, rerun the scene importer and
`./flow build robot_simulation` from the workspace root. The importer verifies
the download and updates only files matching the previous pin. Local edits
stop the import. Keep `worlds/lab_twin/`, generated files and installed copies
local. Later launches work offline.

The [converter](robot_simulation/lab_scene.py) fixes the 2-Hi machine and room
joints at zero. It preserves the floor and wheel friction. With independent
height checks and full collisions, the 5 cm map projects obstacles in the
0.10–1.80 m interval used in the supplied nvblox configuration. The simulator
retains the complete solids and height bands. Turning off full collisions
groups small fittings over occupied cells and can change camera hits.
Hallway and layout walls and floors reuse the lab's cmu and concrete textures at the same scale.
[`layout.py`](robot_simulation/layout.py) builds them from a plan in metres (east, north, origin
at the lab door) and rotates it so plan west is lab south. The lab, its docks and rail heights
stay where they are. Gaps between spaces become 0.1 m walls, and `openings` cut doors.
The middle rooms use explicit wall lines (chamfers, a V notch, partitions) with glass windows
and a pillar. By default, the ceiling follows the outline of the five central rooms, with a
light panel in each. Use `ceiling:=false` for no ceilings or `show_ceiling:=true` for the full building.
Glass is solid to the sensors. The four middle-room doors reuse the lab's door model, closed,
on the chamfered walls. Loop hallways are 2.4 m wide, openings have 2.14 m lintels, and
`corner_cuts` chamfer the lobby corners: the diagonal is mitred into the wall faces it meets, and only
its free triangle is drawn. The expanded layout has a single friction surface at z = 0 across
the lab, rooms and thresholds. The map and height checks exclude gaps outside the plan.
Height checks retain each diagonal wall's yaw. The launch views show plan north up.
[`person.py`](robot_simulation/person.py) builds a 1.71 m, 70 kg person from cylinders, a box
and a sphere (the batched camera has no capsule support), refuses poses in the rolling-mill room,
and `person_keepout.txt` in the launch directory gives that rectangle. The default
[walker](robot_simulation/person_walker.py) goes up and down one hallway
lane at up to 0.6 m/s, turns at both ends and waits before overtaking
the robot from behind. Only the simulated walker uses the robot's world pose.
Navigation receives the moving obstacle through the camera.
Robot spawns must stay at least 1 m from the full route. `people:=none` disables it.
Set `FLOW_WALKER_LOG=/path/file` to record its poses. Robot-person contact is not yet verified.
The generated lab uses a 5 ms physics step (200 Hz), an integer multiple of
the IMU, EKF and wheel-odometry rates. The [clock relay](../robot_clock_relay)
forwards the latest simulation timestamp at 50 Hz in the lab. `clock_rate:=0`
forwards every step. The source world and maze retain 1 ms.
The launch prints temporary SDF, map and view paths.
See [navigation goals](../robot_navigation/README.md#rolling-mill-lab).

The five sealed middle rooms hold visual-only materials-lab furniture (benches, polishers,
furnaces, a universal testing machine, fume hoods, a glovebox, shelving). The primitives are in
[`furnishing.py`](robot_simulation/furnishing.py) and the placements are the `furnishings:` block of
the layout YAML, keyed by the `rooms:` bounds. `furnishings:=false` hides visual-only furnishings.
In `solid_rooms`, furniture stays visible and its collision box includes equipment on the bench.
Quote the YAML key `'on'` for these placements so PyYAML reads it as a string.

Room 150, beside the lab, holds solid props ([`props.py`](robot_simulation/props.py)): three
gray machines and two stacks of cartons, each with a matching box collision, so they appear in the
map and the camera. They leave an open S-shaped route from the lab door to the west door, at least
1.1 m wide everywhere (a test checks that an 0.8 m robot fits), and they touch each other and both
walls, so the back of the room is sealed. Old machines (lathe, mill, drill press, bandsaw, tool
chest, grinder) fill that back space as visuals only. The cartons are drawn with the Gazebo Fuel
cardboard-box mesh in `worlds/props/cardboard_box/` (CC0 per Fuel, see its `LICENSE.md`). The
`props:` block of the layout sets the solids and `wall_doors:` mounts the lab's closed door and a
men's-room sign on a wall face with nothing behind it; the door is solid like the wall.

Two solid electrical boxes sit in room 150. On the east wall in Room 142,
the wire-EDM cabinet and console have separate collision boxes. The tank
opening is offset from the combined footprint. The center is at plan north
7.035 m. [Dock 4](../../Progress_Reports/lab_sim_to_real_2026-12-23/dock4.png)
faces the tank from plan east 5.82 m, 0.58 m short of the cabinet front.
Use `./flow dock4` with the default lab after navigation activates.

Room 142 and its vestibule are furnished as a materials lab: procedural machines (testing machine,
furnaces, fume hoods, glovebox, mill, lathe, benches) plus Gazebo Fuel models from Open Robotics
(vending machines, metal cabinets, storage racks, fridges, drums). Every item has a box collision,
and a test checks that an 0.8 m robot can still drive through both rooms. The `models:` block
places Fuel models, which are drawn with their meshes, and `solid_rooms:` makes the furniture in a
room solid. All third-party meshes are in `worlds/props/`, with authors and licenses in `CREDITS.md`
(CC BY 4.0 needs that credit kept; CC0 does not). Every license was checked against Fuel's
metadata on 2026-12-22. Textures not from Fuel are drawn by the scripts in `scripts/`.
Some props in sealed rooms also use CC BY 4.0 meshes, credited the same way. The two vending
machines stand against the west wall of the south-west lobby, below the cut corner. The fire
extinguisher is in a glass case set into the south hall's west wall (`extinguisher_cases:`), centred
between the south wall and the machines, with the frame 8 cm proud of the wall. Three stacks of
cartons sit along the north hall's north wall, with two shrink-wrapped crates and a machine east of
them. The walker stays in the hallway, clear of the machines, crates and cartons.

The loop hallways (`tile_floors:`) use 1 ft marble and beige tiles on the diagonal; the texture is
`worlds/props/hall_tile/hall_tile.png`, drawn by `scripts/make_hall_tile.py`. All other spaces keep
the lab's concrete.

## Rail joint in Gazebo

The imported `rail_carriage` adds 21.2 kg. A PID position controller holds
`linear_rail` against gravity. Gazebo bridges `/joint_states` and
`/rail/joint_command` in joint metres, zero at the exported pose. Navigation
ramps the command at up to 0.10 m/s. One simulated 0.6 m move peaked at
0.106 m/s. The future hardware interface requires velocity control.

## Depth camera

The [camera plugin](../robot_gpu_camera/README.md) traces rays against
current collision shapes, including newly inserted objects. CUDA and
Bullet use the same physical scene. The temporary world under
`/tmp/flow_sensors_*` replaces the ground collision with a slab to avoid
false DART hits. The SDF stays intact. Floor support ends at
the visible 100 × 100 m boundary.

| Parameter | Default | Constraint |
|---|---|---|
| `camera_ray_width`, `camera_ray_height` | 80 × 45, lab CUDA 160 × 90 | Separate from the CUDA 848 × 480 depth image |
| `camera_hfov`, `camera_vfov` | 90°, 65° | Each between 0° and 180° |
| `camera_near`, `camera_far` | 0.25, 6 m | Positive near below far |
| `camera_fps` | 30 Hz, lab CPU 10 Hz | Positive, simulation time |
| `camera_batch` | false; lab true | Use one live Bullet collision snapshot per frame instead of individual Gazebo physics queries |
| `camera_x`, `camera_y`, `camera_z` | 0.3075, 0, 0.3205 m | Ground-referenced |
| `camera_roll`, `camera_pitch`, `camera_yaw` | 0, auto, 0 | Radians, positive pitch down |

```bash
ros2 launch robot_simulation flow_base_sim.launch.py \
  camera_hfov:=90 camera_vfov:=65 camera_x:=0.3075 camera_z:=0.3205 \
  camera_fps:=30 gui:=true
```

Gazebo and URDF share the mount, compensating for the wheel-center SDF origin.
Auto pitch assumes level ground and zero roll/yaw. At deck height the level view
meets ground at X≈0.811 m. Higher mounts tilt down as needed for
`camera_ground_distance`. Pose overrides leave the rail and footprint fixed.
Recheck the envelope when moving the camera.

### Camera topics

The [live viewer](../../Progress_Reports/lab_sim_to_real_2026-12-23/depth.png)
subscribes to `/camera/depth/image_raw`. Reopen it with `./flow depth`.
The matching pinhole calibration is on `/camera/depth/camera_info`.
The bridge publishes `/camera/depth/points` as `PointCloud2` in
`camera_depth_frame` (X forward, Y left, Z up). First hits outside the optical
depth range become NaNs. Near objects still occlude farther ones.

`camera_to_scan` alone publishes `/scan`. It transforms points into level
`camera_scan_frame` at Z=0.22 m, keeps heights 0.10–1.75 m, then projects
horizontal distances into 0.5° bins. The default scan spans ±45° and
0.25–6 m. Missing returns exceed `range_max` and never establish free space.
Thin objects, low obstacles, overhangs and side or rear hazards can escape
detection. Costmaps and collision monitoring use raw scans. AMCL consumes
`/scan_localization`.

With `use_imu:=true`, simulation adds covariances to `/wheel/odometry/raw`
for `/wheel/odometry`. The mount IMU requests 100 Hz on `/camera/imu`.
The [EKF](../robot_state_estimation/README.md) owns `/odom` and
`odom -> base_footprint`. `use_imu:=false` restores direct wheel odometry and TF.

The ideal depth model omits stereo failures, illumination, material effects,
USB latency and RGB. Hardware needs the Orbbec driver, measured left-IR
origin, bracket transform and sensor calibration.
See [Gemini specifications](https://store.orbbec.com/products/gemini-335l)
and [datasheet](https://www.orbbec.com/wp-content/uploads/2025/06/Gemini-330-series-Datasheet-V1.6.pdf).

### Checks

```bash
python3 src/robot_simulation/scripts/check_cpu_camera.py --gpu  # Require a CUDA frame
python3 src/robot_simulation/scripts/check_cpu_camera.py         # Native Gazebo rays
```

While running, inspect the cloud in RViz with fixed frame `odom`. Empty
floor should produce no valid scan obstacles.

```bash
timeout 6 ros2 topic hz /camera/depth/points
ros2 topic info /scan -v
ros2 topic echo /scan --once --field header
timeout 4 ros2 run tf2_ros tf2_echo base_link camera_depth_optical_frame
```

## Maze navigation

```bash
ros2 launch robot_navigation maze_navigation_launch.py \
  gui:=true camera_fps:=10
```

Omit the seed for a fresh maze or use `seed:=42` for repeatability. Set
`output_dir` to override temporary output. AMCL starts at spawn. Wait for
localization and navigation to activate before sending an RViz goal.

The maze uses 2.5 m corridors and 0.5 m walls.
The padded travel footprint is 66 × 80 cm. Keep Gazebo
and RViz visible to move obstacles. Supported WSL systems select Mesa D3D12
for graphics unless overridden. The maze defaults to native CPU rays.
The lab selects CUDA when available. State estimation and navigation use the CPU.

For seed 1400869175, merging wall runs reduced boxes from 242 to 126 and
improved real-time factor from 0.34 to 0.60 in one visible check.
10 Hz simulated sensing yielded about 6 Hz wall-clock.

## Manual motion checks

Use only the standalone simulator in an isolated domain without Nav2 or
hardware. Source both environments in another terminal. Run one motion at
a time, followed by its zero command. Expect forward, sideways, then yaw.

```bash
ros2 topic pub --rate 10 --times 20 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.25}, angular: {z: 0.0}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.0}, angular: {z: 0.0}}"

ros2 topic pub --rate 10 --times 20 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {y: 0.25}, angular: {z: 0.0}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.0}, angular: {z: 0.0}}"

ros2 topic pub --rate 10 --times 20 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.5}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.0}, angular: {z: 0.0}}"
```

```bash
ros2 topic echo /odom --once
ros2 topic echo /tf --once
timeout 6 ros2 topic hz /odom
```

For Gazebo Transport alone, share the explicit partition and stop after testing.

```bash
gz topic -t /model/flow_base/cmd_vel -m gz.msgs.Twist \
  -p 'linear: {y: 0.25}, angular: {z: 0.0}'
```

```bash
gz topic -t /model/flow_base/cmd_vel -m gz.msgs.Twist -p 'linear: {y: 0}, angular: {z: 0}'
```
