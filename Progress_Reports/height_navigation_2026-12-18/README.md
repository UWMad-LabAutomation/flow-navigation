# Raised rail clearance at the mill

Visible Gazebo and RViz, software GL, imported lab and folded robot, Omni,
CPU camera at 10 Hz, wheel and IMU fusion. The [reproduction commands](../../src/robot_navigation/README.md#turning-between-the-mill-and-bench)
use the same Nav2 launch profile. Each run started a fresh simulation.
Gazebo poses were sampled for evaluation only.

| NavigateToPose trial | Status | Final position error | Final heading error |
| --- | --- | ---: | ---: |
| 180° at (0.615, -0.822) m from yaw 1.333 rad | Succeeded | 1.18 cm | 2.50° |
| Same turn after recovery and collision lookup changes | Succeeded | 1.02 cm | 2.93° |
| Default spawn to (0, -0.85) m at yaw π/2 | Succeeded | 6.58 cm | 0.73° |

[Measurements](results.json) use goals in X, Y, yaw and sampled poses in
simulation seconds, X, Y, yaw (metres and radians). Status 4 denotes success.
Errors compare the last Gazebo sample with the goal using wrapped yaw.
All three actions produced one plan each. The controller logged missed
20 Hz cycles and RViz logged an indexed-image shader link error.
The runs do not verify display correctness, contact forces or real-time operation.

The imported-room test sampled headings at 1° increments at the turn point.
Synthetic C++ tests cover an obstacle that strikes the raised arms only during
rotation, a low obstacle at the same XY, live obstacle removal and map alignment.
The simulation uses a fixed raised rail. Results apply to the tested poses
and do not establish physical clearance or validate moving arms.
