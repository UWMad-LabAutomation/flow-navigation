# Obstacle avoidance in maze 4230490790

Visible Gazebo/RViz on WSL, domain 148, isolated partitions. AMCL initialized
at (−22.5, 22.5) m facing east. Gazebo supplied measurements only.

```bash
cd ~/robot_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch robot_navigation maze_navigation_launch.py \
  seed:=4230490790 robot_model:=lab_twin sensor:=camera camera_backend:=cpu \
  camera_fps:=10 use_imu:=true gui:=true use_rviz:=true
```

Before sending the goal (−12.5, 12.5) m at yaw zero, insert static cylinders
(radius 0.5 m, height 1 m) at (−19.325843, 13.263714) and
(−15.105714, 11.727888) m. Both runs succeeded.

![Closest passes](clearance.png)

| Tuning | First gap | Second gap | Peak position error |
|---|---:|---:|---:|
| [First](first_run.json) | 6.1 cm | 32.4 cm | 4.4 cm |
| [Final](final_run.json) | 19.6 cm | 34.4 cm | 5.5 cm |

[Sampled gaps](clearance_samples.csv) use the original unpadded rotated
rectangle (X −0.28 to +0.34 m, Y ±0.41 m). Position errors
compare map-to-base TF against timestamp-interpolated Gazebo truth.
Final near-collision cost 100,
critical penalty 400 and map-filter tolerance yielded 2.35 cm position RMSE
on this route. AMCL lost returns in 90/349 paired scans.
Costmaps and monitor retained raw scans.

## Blocked corridor

A 0.30 × 2.50 × 1 m box at (−10.5, 12.5, 0.5) m blocked (−8, 12.5) m.
[Nav2](blocked.log) tried three plans, waited, backed up once and stopped
with code 208. Recovery preserved both costmaps. Global lethal cylinder counts
stayed at 9 and 42 lethal cells from 42.039 to 61.000 s. The barrier added
46 nearby. Hidden marks may persist until observed again.

Navigation tests passed 41 checks with one copyright skip.
RViz startup and controller timing warnings occurred. These runs establish
no minimum clearance, full-maze reliability or hardware performance.
