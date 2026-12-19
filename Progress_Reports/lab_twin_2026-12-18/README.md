# LinearBot navigation model check

Tested on 2026-12-18 in ROS 2 Jazzy and Gazebo Harmonic. The importer
verified the assembled URDF and 22 STL files at lab-twin revision
`2ab0d5c2b5cf89a2654a287fc14be7c97a198efb`. The private inputs, derived
Xacro and local screenshots (`gazebo.png`, `rviz.png`) are Git-ignored.

## Visible simulation

The default D3D12 path failed to create the Gazebo GUI OpenGL context on this
WSL session. Software OpenGL worked for this launch. RViz logged an indexed
image shader error during startup. The final window showed the map, costmaps,
robot, active localization and navigation, and goal reached.

```bash
cd ~/robot_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch robot_navigation maze_navigation_launch.py \
  robot_model:=lab_twin sensor:=camera camera_backend:=cpu camera_fps:=10 \
  use_imu:=true gui:=true use_rviz:=true width:=5 height:=5 seed:=19
```

The test used isolated ROS domain 137 and localhost discovery. After setting
AMCL's initial pose to (-2.5, 2.5) m at yaw 0, the point cloud, IMU,
odometry, AMCL pose and scan all arrived. Only `camera_to_scan` published
`/scan`. Both lifecycle managers activated. The run included startup TF
warnings and some dropped messages.

Nav2 returned **SUCCEEDED** with error code 0 for (-2.5, 0) m at yaw -90°.
The subsequent Gazebo world pose was (-2.4602, -0.0462) m, about 6.1 cm
from the goal. Ground truth was read for verification only.

## Geometry and sensor checks

- ROS check_urdf parsed the model. Gazebo validated the generated maze SDF.
- The travel geometry test checked mesh vertices against the footprint,
  collision boxes and rail-to-camera alignment.
- The CPU camera script passed FOV, inserted/moving obstacle, occlusion,
  near/far clipping and floor checks. A shelf collision initially produced
  false hits. Keeping the shelf visual-only in Gazebo reduced maximum
  floor-height error to 0.000176 m. The separate isolated sensor test
  measured 30 Hz in simulation time.

This covers one short navigation goal with fixed arms, a fixed lift,
provisional camera mount and MecanumDrive approximation. It does not
establish long-maze reliability, articulated motion, or physical performance.
