# Gazebo rolling mill lab navigation

The [lab launch](../../src/robot_navigation/launch/lab_sim.py) uses the
[2-Hi room export](https://github.com/UWMad-LabAutomation/lab-twin/tree/2ab0d5c2b5cf89a2654a287fc14be7c97a198efb/scenes/rolling_mill/urdf)
and the locally generated 76 cm arm-base model. Tests used visible Gazebo
Harmonic and RViz, software GL, CPU camera at 10 Hz, IMU fusion, AMCL,
5 cm cells, the Omni planner and MPPI. No physical robot or live SLAM was
involved. Gazebo poses supplied measurements only.

## Results

[Recorded goal measurements](goals.json) list requested poses as X, Y,
yaw in metres and radians. Initial, final and estimated poses also include
simulation time as the first field. Errors below compare the last sampled
Gazebo pose to the goal, after the action completed.

| Start / goal | Goal X, Y (m) | Final position error | Final yaw error | Empty scan samples |
| --- | --- | ---: | ---: | ---: |
| Default start to center | 0.00, -0.85 | 6.64 cm | 1.05° | 5 / 62 |
| Center to drive end | 0.65, -0.85 | 7.02 cm | 0.78° | 50 / 58 |
| Return to start | -0.75, -0.85 | 6.69 cm | 0.22° | 48 / 85 |
| Open side with 90° turn | -1.45, 1.05 | 7.61 cm | 3.63° | 0 / 89 |

All four Nav2 actions succeeded with one plan each. The first three used
the same session starting at (-0.75, -0.85, π/2). The turn started at
(-2.55, 0.55, 0) in a fresh session. All target headings were +90°.
The temporary measurement client crashed during cleanup after saving the
first grouped result. The Nav2 action had already succeeded. Explicitly
unsubscribing from Gazebo before client shutdown resolved this for the
remaining tests. The launch itself remained active.

The complete collision model also reached the center with a 10.60 cm
measured error, despite Nav2 estimating about 7 cm. In short startup
samples, 1,570 individual shapes gave 4.47 simulated seconds in 52.33 wall
seconds. The 481-shape model gave 22.16 simulated seconds in 80.56 wall
seconds. These are different sample windows on WSL with visible software
rendering. Real-time performance remains open. Some controller cycles
missed their requested rate.

The room map is 113 × 93 cells. Tests independently reprojected both
exported Gazebo collision sets and matched the saved occupancy data
cell for cell. The camera can have zero usable returns near the machine
when the mill is inside the 25 cm near clip. Counts are from scan timestamps
seen during each observation window, including startup and settling.
The successful tests relied on the static map and short-term odometry.
They do not demonstrate detection of newly introduced side obstacles,
precision docking or safe hardware operation.

[Launch and pose instructions](../../src/robot_navigation/README.md#rolling-mill-lab)
