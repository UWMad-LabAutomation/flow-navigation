# FLOW wheel/IMU state estimation

With `use_imu:=true` (default), `robot_localization` fuses wheel vx, vy and yaw
rate with the Gemini gyro. TF rotates all gyro axes into the base frame.
Orientation and linear acceleration are excluded. Gyro bias accumulates.
AMCL supplies `map -> odom`. The EKF alone publishes `/odom` and
`odom -> base_footprint`. Set `use_imu:=false` for wheel-only simulation.

## Planned hardware wiring

These examples require the Orbbec driver and a wheel source. Hardware bringup
and calibration are pending.

```bash
ros2 launch orbbec_camera gemini_330_series.launch.py \
  enable_gyro:=true enable_accel:=true enable_sync_output_accel_gyro:=true \
  enable_point_cloud:=true
```

```bash
ros2 launch robot_state_estimation state_estimation.launch.py \
  use_sim_time:=false wheel_odom_topic:=/wheel/odometry \
  imu_topic:=/camera/gyro_accel/sample
```

Publish calibrated twist covariances, connect the wheel child frame to
`base_footprint` and disable competing odometry TF. Measure the mount and
update it during elevator motion. Set `camera_nominal_depth_frames:=false`
when the driver supplies internal TF. Verify `camera_accel_gyro_optical_frame`,
the [topics](https://orbbec.github.io/OrbbecSDK_ROS2/en/source/camera_devices/4_application_guide/topics.html)
and [parameters](https://orbbec.github.io/OrbbecSDK_ROS2/en/source/camera_devices/4_application_guide/launch_parameters.html).
Simulation uses `/camera/imu`.

The Orbbec cloud uses `/camera/depth/points`. Changing the camera profile
does not calibrate IMU noise. Verify gyro bias and wheel covariances
independently before relying on hardware odometry. Wheel slip also affects accuracy.

## Isolated checks

Use fresh output paths in a sourced workspace.

```bash
python3 src/robot_state_estimation/scripts/check_imu_fusion.py \
  --output /tmp/flow_imu_bias_check
python3 src/robot_state_estimation/scripts/check_simulated_imu.py \
  --output /tmp/flow_imu_physics_check
```

The first checks gyro correction under wheel bias and lateral motion. The
second checks Gazebo mount rotation, TF ownership and rates. Recorded rates
were ~95 Hz IMU (100 requested) and 50 Hz filtered odometry in simulation time.

The 24 s motion test interpolates truth to sensor timestamps and saves
`accuracy_samples.npz`. Peak EKF errors were 9.03 mm and 0.116°, with gyro
RMSE 0.001019 rad/s. Global AMCL errors reached 0.146 m and 3.25° on the
three-goal inserted-obstacle course. These results apply to simulated noise.
