# Raised rail clearance at the mill

[Reproduce](../../src/robot_navigation/README.md#turning-between-the-mill-and-bench)
with folded arms, fixed raised rail, Omni, 10 Hz CPU camera and wheel/IMU
fusion. Each trial used fresh visible Gazebo and RViz with software GL.

| Trial | Position error | Yaw error |
|---|---:|---:|
| 180° at (0.615, −0.822) m from 1.333 rad | 1.18 cm | 2.50° |
| Repeat after recovery and collision changes | 1.02 cm | 2.93° |
| Center (0, −0.85) m, yaw π/2 | 6.58 cm | 0.73° |

[All three](results.json) succeeded with one plan each. The turn point
was sampled every degree. Errors use final
Gazebo poses and wrapped yaw. Controller cycles missed 20 Hz and RViz
reported a shader error. Contact forces, moving arms, real-time operation
and physical clearance remain unverified.
