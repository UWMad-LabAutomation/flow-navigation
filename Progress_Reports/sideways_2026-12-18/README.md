# Sideways navigation and selective obstacle clearing

Visible Gazebo Harmonic and RViz ran with Jazzy, software GL, 10 Hz CPU
camera, wheel/gyro EKF, AMCL and 5 cm grid. Truth supplied measurements only.

## Geometry

The 74.5 cm rail’s original plates spanned −40.45 to +40.55 cm. Local
flanges now end at ±38 cm. Only two visuals and two collision boxes changed
among 58 elements. Arm transforms, original STL and 61 cm spacing stayed
fixed. With 2 cm padding per side, the footprint measures 66 × 80 cm.

## Gazebo measurements

- [Open maze, original plates](open_maze.json) achieved 2.03 m lateral travel
  toward a 2.10 m goal with 2.04° peak heading error.
- [80 cm passage, original plates](narrow_original_bases.json) succeeded
  after Omni tuning with 2.79° peak error.
- [76 cm plates](narrow_76cm.json) succeeded on one 43-pose zero-yaw plan.
  Lateral travel reached 2.033 m, peak X deviation 2.71 cm, peak yaw 2.31°
  and final error 6.9 cm within 8 cm tolerance.
- [Moving box](box_observations.json) changed lethal cell counts in both
  costmaps from zero to eight and back to zero when farther returns appeared.

Walls at X=−22.85 and −22.05 m span Y=19.5–22 m. Sideways entry puts
66 cm across the gap. Sampled padded corners cleared extended wall lines
by at least 4.72 cm. Facing forward leaves zero nominal width margin.

The near wall entered the 25 cm blind zone. **78 of 144 scans were empty.**
Navigation relied on the static map and odometry. Empty scans cannot establish
free space. New side obstacles and physical clearance remain unverified.

## Reproduce the narrow course

Build and source the updated local model in a free ROS domain.

```bash
course=$(python3 Progress_Reports/sideways_2026-12-18/narrow_course.py)
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch robot_navigation navigation_launch.py \
  map:="$course/maze.yaml" world:="$course/maze_world.sdf" \
  robot_model:=lab_twin planner:=omni set_initial_pose:=true \
  initial_x:=-22.5 initial_y:=22.5 sensor:=camera camera_backend:=cpu \
  camera_fps:=10 use_imu:=true gui:=true use_rviz:=true
```

Start at (−22.5, 22.5) m and target (−22.5, 20.4) m, both facing east.
Forward lattice queries at 0.45 and 0.60 m also succeeded.
The direct sweep avoids an unnecessary lattice turn. Omni reduced inflation
penalties after an entrance stall. Controller warnings and one map-server
startup stall occurred.

For the Hybrid box test, use seed 4230490790. Move the 12 × 30 × 50 cm
box from (−21.70, 22.50, 0.25) to (−22.50, 20.50, 0.25) m to reveal the wall.
[Clearing tests](../../src/robot_costmap_plugins/test/test_observed_layer.cpp)
cover occlusion, timestamps, endpoints and rolling windows. Hidden marks
can persist until observed again.
