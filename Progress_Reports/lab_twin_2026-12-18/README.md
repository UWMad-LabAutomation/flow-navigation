# LinearBot navigation model check

Jazzy/Harmonic, 2026-12-18. Verified the URDF and 22 STLs at
`2ab0d5c2b5cf89a2654a287fc14be7c97a198efb`. Keep assets, Xacro and screenshots
private. WSL D3D12 initialization failed. Software GL worked despite RViz
shader warnings.

```bash
cd ~/robot_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch robot_navigation maze_navigation_launch.py \
  robot_model:=lab_twin sensor:=camera camera_backend:=cpu camera_fps:=10 \
  use_imu:=true gui:=true use_rviz:=true width:=5 height:=5 seed:=19
```

In localhost domain 137, initialize AMCL at (−2.5, 2.5) m, yaw 0.
Both managers activated despite startup TF warnings and message drops.
Cloud, IMU, odometry, AMCL poses and scans arrived. Only `camera_to_scan` published `/scan`.

Nav2 reached (−2.5, 0) m, yaw −90°, with 6.1 cm Gazebo error at (−2.4602, −0.0462) m.
URDF, SDF, geometry, alignment, occlusion and clipping checks passed.
The separate sensor check covered moving objects and both fields of view.
A visual-only shelf reduced floor error to 0.000176 m. Isolated camera
rate reached 30 Hz simulated. One fixed-pose goal leaves articulated motion,
long mazes and hardware unverified.
