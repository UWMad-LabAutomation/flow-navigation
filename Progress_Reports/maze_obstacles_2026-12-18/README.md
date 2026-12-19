# Obstacle avoidance in maze 4230490790

The final run reached the goal past both cylinders. The robot stopped after a
separate test blocked the entire corridor. These are simulation results for
one section of the maze.

![Travel footprint at each closest pass](clearance.png)

## Test setup

Both runs used the fixed lab-twin model, visible Gazebo and RViz, software
OpenGL on WSL, ROS domain 148 and isolated Gazebo partitions. Maze AMCL
initialized at (-22.5, 22.5) m at yaw zero without manual input. Gazebo
poses were collected for measurement only.

```bash
cd ~/robot_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch robot_navigation maze_navigation_launch.py \
  seed:=4230490790 robot_model:=lab_twin sensor:=camera camera_backend:=cpu \
  camera_fps:=10 use_imu:=true gui:=true use_rviz:=true
```

The seed recreates the maze. The test added two static cylinders after launch,
before sending the goal. Each had a radius of 0.5 m and height of 1 m.
Centers were (-19.325843, 13.263714) and (-15.105714, 11.727888) m, from
the previous stopped simulation. The goal was (-12.5, 12.5) m at yaw zero.
This shorter goal isolates the turn and two passes. The original distant
goal, obstacle insertion timing and possible object motion were not replayed.

| Run | First gap | Second gap | Maximum position error | Goal |
| --- | ---: | ---: | ---: | --- |
| [First tuning](first_run.json) | 6.1 cm | 32.4 cm | 4.4 cm | Succeeded |
| [Final tuning](final_run.json) | 19.6 cm | 34.4 cm | 5.5 cm | Succeeded |

Both runs used the map filter, reduced AMCL noise, stronger MPPI cost
weight and earlier lateral avoidance. The second used near-collision cost
100 and critical penalty 400, and included a floating-point tolerance on
the edge of the map filter's search disk. These are two observations,
not guaranteed minimum clearances or a comparison with the original code.

Gaps use the closest point on the oriented unpadded footprint rectangle
(X from -0.28 to +0.34 m, Y from -0.41 to +0.41 m) to each cylinder center
minus its radius. [Sampled measurements](clearance_samples.csv) include both
minima. Position errors compare map-to-base TF with timestamp-interpolated
Gazebo truth. The final position RMSE was 2.35 cm. Of 349 paired scans, 90
had fewer finite in-range returns for AMCL. Both obstacle layers and collision
monitor subscribed to the original scan.

## Blocked corridor

After arrival, a static box at (-10.5, 12.5, 0.5) m sized 0.30 × 2.50 × 1 m
blocked the passage to (-8, 12.5) m. Nav2 tried planning three times, waited,
backed up once and returned code 208 (no valid path). The [final log](blocked.log)
shows the sequence. Neither costmap was cleared by recovery.

At simulation time 42.039 s, the global costmap had 9 and 42 lethal cells in
originally free space within 0.10 m of the two cylinder surfaces behind the
robot. At 61.000 s after recovery, both counts were unchanged and there were
46 lethal cells near the barrier front. This verifies retention in this run.
Moving objects can leave stale marks until observed again.

RViz logged a startup shader error and dropped some startup messages. One
controller deadline warning occurred during the final run. The navigation
package tests passed 41 checks with the pre-existing copyright test skipped.
No physical robot, multi-goal run or full-maze reliability test was performed.
