# LinearBot readiness, 2026-12-19

**Simulation only. The repository cannot drive the physical LinearBot.**
Branch `12-19-2026-lab_sim-launch`.

## Changes and tests

Cleanup removed LiDAR, rendered depth and upright arms.
Navigation now requires `map:=` for `navigation_launch.py`. A full-body
Omni search resolved dock 1 departure. Scan marks require two observations
and are suppressed beside mapped obstacles. Dock tolerances are 0.08 m
and 0.08 rad. Visible tests covered departure and stray cells.

Before hallway changes, 160 tests ran with zero failures and nine skips.
Headless 1 m hallway runs reached up to six of eight goals through four
turns. Another stalled in the doorway. The wider 1.5 m hallway with 1 m
openings remained untested.

`lab_sim.py slam:=true hallway:=true` builds a flat camera grid. Scan
matching drifted 0.65 m, so this uses optimistic wheel/gyro odometry.
Save with `map_saver_cli` and reload using `map:=<file>.yaml`. Two
first-leg goals passed headless. Keyboard driving and RViz remained untested.

## Hardware gaps

Based on [LinearBot](https://doc.i2rt.com/products/linear-bot.html) and
[Flow Base](https://doc.i2rt.com/products/flow-base.html) documentation
reviewed 2026-12-19. Verify on hardware before deployment.

1. **Base bridge.** `/cmd_vel` ends at Gazebo. Implement one `FlowBaseClient`
   sender for navigation and manipulation. Use `with_linear_rail=True`,
   `frame="local"` and a shape `(4,)` NumPy array `[x, y, theta, rail_vel]`
   (forward, left, counterclockwise, up). Publish `/wheel/odometry` from
   `get_odometry()` and `linear_rail` feedback from `get_linear_rail_state()`.
   Test with the base raised.
2. **Independent stop.** Send explicit zeros on timeout. The client repeats
   commands every 20 ms, defeating the roughly 0.2 s inactivity stop during
   ROS stalls. The limiter timeout is 0.5 s. Resolve client per-axis clipping
   at 0.5 m/s versus the combined 0.63 m/s cap without changing direction.
3. **Bringup.** Add a hardware launch without Gazebo or simulation time,
   configure addresses and limits, and test arm64 on Jetson.
4. **Gemini.** Add the Orbbec driver, replace simulated `/camera/imu` and
   measure the mount. Side, rear and low nearby hazards can escape detection.
5. **Rail.** Convert position targets to velocity. The driver calibrates metres per
   motor radian during startup. Enforce 0.10 m/s despite
   the 0.5 m/s client default. Clear the full upward then downward homing
   stroke on every Pi server start.
6. **Localization.** Integrate the missing cuVSLAM/nvblox grid script and
   external localization. Wheel odometry drifts.

Powered casters steer before changing direction. Without parking brakes, the
base can roll. E-stop and remote override awareness are missing.

The 80 kg simulation assumption needs weighing. Documentation lists 28.5 kg
without battery and 80 kg maximum payload. Both recorded camera positions
were provisional. The lab used a deck mount
at (0.3075, 0, 0.3205) m and the maze used a rail mount at 1.25 m.
The folded 0.62 × 0.76 m footprint,
rail clearance and docks come from models. `dock1` is provisional.
Arm joint feedback is absent.
