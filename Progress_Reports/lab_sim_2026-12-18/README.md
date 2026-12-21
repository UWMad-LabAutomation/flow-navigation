# Gazebo rolling mill lab navigation

The [lab launch](../../src/robot_navigation/launch/lab_sim.py) used the
[2-Hi room](https://github.com/UWMad-LabAutomation/lab-twin/tree/2ab0d5c2b5cf89a2654a287fc14be7c97a198efb/scenes/rolling_mill/urdf),
76 cm plates, visible Gazebo/RViz, software GL, 10 Hz CPU camera,
IMU fusion, AMCL, Omni and MPPI. All four [goals](goals.json) succeeded
with one plan each. Errors use final Gazebo samples.

| Goal X,Y (m) | Position error | Yaw error | Empty scans |
|---|---:|---:|---:|
| Center (0, −0.85) | 6.64 cm | 1.05° | 5/62 |
| Drive end (0.65, −0.85) | 7.02 cm | 0.78° | 50/58 |
| Return (−0.75, −0.85) | 6.69 cm | 0.22° | 48/85 |
| Turn (−1.45, 1.05) | 7.61 cm | 3.63° | 0/89 |

All goals faced +90°. The first three shared a session starting at (−0.75, −0.85, π/2).
The turn used a fresh session starting at (−2.55, 0.55, 0). Explicit Gazebo unsubscribe
resolved a measurement-client cleanup crash after the first result.

Both collision sets matched the 113 × 93 grid cell-for-cell. The 1,570-shape
model advanced 4.47 simulated seconds in 52.33 wall seconds. The 481-shape
version advanced 22.16 in 80.56. Sampling windows differed on WSL and controller cycles slipped.
Full geometry gave 10.60 cm center error versus ~7 cm estimated.

Inside the 25 cm near clip, navigation relied on static mapping and odometry.
Side hazards, precision docking, live SLAM and physical hardware remain unverified.
[Launch and poses](../../src/robot_navigation/README.md#rolling-mill-lab)
