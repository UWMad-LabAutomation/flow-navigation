# LinearBot readiness, 2026-12-19

Branch `12-19-2026-lab_sim-launch`. Everything here was done in simulation.
**The repository cannot drive the physical LinearBot yet.**

## What changed

- **Cleanup:** removed LiDAR mode, the rendered-camera backend, the upright-arms
  model and reports from before 2026-12-18. `navigation_launch.py` now needs `map:=`.
- **Omni planner:** added a full-body x/y/heading search for when its other paths
  would clip. This fixed the failed departure from dock 1.
- **Stray costmap cells:** a scan mark now needs two scans in a row and is ignored
  beside a mapped obstacle.
- **Docking:** navigation goal tolerance now matches the dock (0.08 m, 0.08 rad).
- **Unknown-lab test:** `lab_sim.py slam:=true hallway:=true` opens the lab door
  into a hallway with four turns and builds a flat 2D grid from the camera.
- **Latest sim change:** hallway widened from 1.0 to 1.5 m with grey walls, a 1 m
  door at each end, open floor outside, and even overhead light without shadows.
  Not driven yet.

- **Teleop mapping:** drive by keyboard with `slam:=true`, save the grid with
  `map_saver_cli`, then navigate on it with `map:=<file>.yaml`. A headless run
  into the first hallway leg passed both goals. Keyboard driving and RViz not run.

## Test results

- 160 tests, 0 failures, 9 skipped, before the hallway and lighting changes.
- Visible Gazebo/RViz runs by the user covered the dock 1 departure and the stray
  cell fix.
- Headless hallway runs at **1.0 m width**: the best passed 6 of 8 goals through
  all four turns; another stuck in the doorway. The 1.5 m width has not been run.
- The hallway test uses `slam_toolbox` with scan matching off, so position comes
  from nearly exact simulated odometry. It drifted 0.65 m with matching on.

## Limitations for real use

Hardware facts come from the i2rt [LinearBot](https://doc.i2rt.com/products/linear-bot.html)
and [Flow Base](https://doc.i2rt.com/products/flow-base.html) pages, read
2026-12-19 and not tried on a robot.

### Missing pieces

| Missing | Detail |
| --- | --- |
| Base bridge | Nothing imports `FlowBaseClient`. `/cmd_vel` ends at the Gazebo base. |
| Hardware launch | Every navigation launch starts Gazebo and uses simulation time. `robot_bringup` is empty. |
| Wheel odometry | Nothing publishes `/wheel/odometry` from `get_odometry()`. |
| Rail adapter | `rail_controller` sends a joint **position** to `/rail/joint_command`. The robot takes a rail **velocity**. |
| Rail feedback | Nothing turns `get_linear_rail_state()` into the `linear_rail` joint state. |
| Camera | No Orbbec driver launch. The EKF expects the simulated `/camera/imu`. |
| Map | The teammate's cuVSLAM to nvblox grid script is not in the repo. |
| Arms | No arm joint state. The footprint assumes the model's folded pose. |

### What the bridge must handle

- Send one 4D command, `[x, y, theta, rail_vel]`, as a NumPy array of shape (4,),
  with `with_linear_rail=True` and `frame="local"`. Axes match ROS: x forward,
  y left, counter-clockwise positive, rail positive up.
- **Stopping:** the robot stops after about 0.2 s without a command, but the client
  resends the last command every 20 ms. A stalled ROS side would not stop the robot
  unless the bridge sends zero itself. The current `/cmd_vel` limiter timeout is 0.5 s.
- **Speed limits:** the client clips each axis to 0.5 m/s by default, below our
  0.63 m/s. Per-axis clipping also changes the direction of diagonal commands.
- **Rail speed:** the client default is 0.5 m/s. Keep our 0.10 m/s cap.
- **One sender:** base and rail share a command, so navigation and manipulation
  must not command through separate clients.

### Robot behavior the sim does not cover

- The rail homes each time the Pi server starts: up to the top, then down. Clear
  the full travel. Nothing here checks that.
- Powered casters must steer before changing direction. The sim uses an ideal
  mecanum drive.
- There is no parking brake. The base rolls when the controller exits.
- Navigation does not know about the e-stop or the remote's API override.
- Odometry is wheel-only and drifts. The docs recommend an external visual source.

### Values that are guesses or unverified

- **Mass:** the sim uses 80 kg in total. The docs give 28.5 kg for the base without
  battery and 80 kg as its **maximum payload**. The full robot has not been weighed.
- **Camera pose:** the lab model uses a deck mount at (0.3075, 0, 0.3205) m; the
  maze model uses a rail mount at 1.25 m. Neither is measured on the robot.
- **Lab geometry:** rail clearance, height checks and dock poses come from the
  lab-twin model. `dock1` is a placeholder pose.
- **Footprint:** 0.62 x 0.76 m from the model. The docs give no chassis size.
- **Jetson:** an arm64 build of this workspace and of i2rt has not been tried.

### Safety

One forward camera cannot see beside or behind the robot, or low objects close to
it. The robot can move sideways and backward into those areas.

## Suggested order

1. Base bridge with its own stop timeout, publishing wheel odometry and rail state.
   Test with the base raised off the floor.
2. Hardware launch without Gazebo, with one config file for addresses, camera pose
   and limits.
3. Gemini 335L driver and camera calibration.
4. Rail velocity adapter.
5. Map and localization from the cuVSLAM and nvblox script.
