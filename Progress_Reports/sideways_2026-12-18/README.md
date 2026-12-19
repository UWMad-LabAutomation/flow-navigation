# Sideways navigation and selective obstacle clearing

These Gazebo Harmonic tests used ROS 2 Jazzy, Nav2, visible Gazebo and RViz
with software rendering, the CPU camera at 10 Hz, wheel/gyro EKF, AMCL and a
5 cm occupancy grid. The robot had the locally generated fixed travel pose.
The test used simulator poses only to measure results.

## Geometry

The original 74.5 cm rail carried two base plates spanning 81 cm overall.
Their outer edges were at -40.45 and +40.55 cm, explaining the previous
82 cm symmetric footprint. Local flange meshes now end at ±38 cm. A before
and after comparison of 58 travel-model elements found only two base visuals
and two base collision boxes changed. Both visual origins, all arm link
transforms and the original base STL digest matched. The mounts remain
61 cm apart. Both costmaps use X from -0.28 to +0.34 m and Y from -0.38 to
+0.38 m plus 2 cm per edge. The padded rectangle measures 66 × 80 cm.

## Gazebo measurements

| Run | Result |
| --- | --- |
| [Unmodified maze, original plates](open_maze.json) | A 2.10 m lateral goal produced 2.03 m lateral displacement. Peak heading error was 2.04°. |
| [80 cm passage, original plates](narrow_original_bases.json) | After tuning Omni-mode clearance scoring the robot reached the goal with peak heading error 2.79°. |
| [80 cm passage, 76 cm plates](narrow_76cm.json) | Nav2 succeeded. A single 43-pose plan kept yaw at zero. Measured lateral travel was 2.033 m, peak X deviation was 2.71 cm and peak absolute yaw was 2.31°. The final center was about 6.9 cm from the requested goal, within the 8 cm tolerance. |
| [Box moved in view](box_observations.json) | On the default Hybrid run with the original plates, the local and global maps each went from zero lethal cells to eight, then back to zero in the original box region when farther wall returns became visible. |

The narrow test added walls at X = -22.85 and -22.05 m (inner faces),
spanning Y = 19.5 to 22 m. The robot entered from the north and stopped
inside the passage. Minimum X clearance for the four padded corners in the
final run was 4.72 cm using the wall lines extended across the whole track.
This is a geometric estimate sampled at simulator poses. The 80 cm padded
width runs **along** the aisle when moving sideways. The 66 cm padded length
runs across it. A forward-facing approach would have zero nominal width margin.

The final run recorded 78 empty raw scans among 144 paired or partially
paired scan timestamps. The wall directly in front of the deck camera was
inside the simulated 25 cm near clip during entry. The robot relied on
the known map and short-term odometry during these intervals. New side
obstacles may go unseen. Empty scans cannot confirm free space. This test
does not establish safe operation in the actual mill, Isaac SLAM performance
or physical robot clearance.

The stock Omni lattice initially chose a roughly 90° turn on a lateral goal.
A direct swept-footprint check now handles clear sideways goals. Two
forward planning-only queries at 0.45 m and 0.60 m returned paths from
the lattice fallback. The first narrow test stalled at the entrance with
the default transit cost penalties. Omni mode now scores overlapping
inflation bands less heavily and checks the footprint every predicted
step. The default Hybrid settings remain available. Some runs reported
controller timing warnings. One launch stalled during map-server activation
before AMCL became active. A fresh launch initialized at the specified pose.

## Reproduce the narrow course

After building and sourcing the workspace with the updated local model, run
the following commands from the workspace root in a free ROS domain.

```bash
course=$(python3 Progress_Reports/sideways_2026-12-18/narrow_course.py)
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch robot_navigation navigation_launch.py \
  map:="$course/maze.yaml" world:="$course/maze_world.sdf" \
  robot_model:=lab_twin planner:=omni set_initial_pose:=true \
  initial_x:=-22.5 initial_y:=22.5 sensor:=camera camera_backend:=cpu \
  camera_fps:=10 use_imu:=true gui:=true use_rviz:=true
```

After activation, set a Nav2 goal at (-22.5, 20.4) pointing east. The
robot starts at (-22.5, 22.5) pointing east. For a robot facing +90°
in the rolling mill scene, a sidestep runs along the scene X axis. Map
alignment and site-specific clearances still need validation.

For the separate box test the unmodified seed was 4230490790. The stationary
robot observed a 12 × 30 × 50 cm box centered at (-21.70, 22.50, 0.25) m.
Moving the box to (-22.50, 20.50, 0.25) m exposed the wall behind it.
Counted cells were in a small region around the original location. The
[unit tests](../../src/robot_costmap_plugins/test/test_observed_layer.cpp)
also cover occlusion, absent beams, repeated timestamps, valid endpoints,
grid-boundary crossings and rolling-window motion. A hidden stale mark may
persist until the camera sees through its cell again.
