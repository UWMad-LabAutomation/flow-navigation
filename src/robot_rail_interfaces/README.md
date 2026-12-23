# robot_rail_interfaces

- `/rail/state` (RailState) reports beam-top height above floor in metres, velocity,
  target, motion and owner.
- `/robot_mode` (RobotMode, transient local) reports ownership and dock.
- `/rail/move` (MoveRail) targets beam height at up to 0.10 m/s.
- `/dock_and_prepare` (DockAndPrepare) navigates, checks clearance, sets height and optionally hands off.
- `/robot_mode/handoff` (Handoff) switches between `NAVIGATION` and `MANIPULATION`.
  Handback requires caller-confirmed `arms_stowed: true`.

The [lab dock targets](../robot_navigation/config/lab_docks.yaml) include
`dock4` at the EDM tank in Room 142. A `rail_position_m` of `.nan` requests
the configured beam height. See the [four shortcuts and handoff examples](../robot_navigation/README.md#vertical-rail-travel-and-handoff).

The caller verifies arm posture. These interfaces provide no arm joint feedback or Gazebo dependencies.
