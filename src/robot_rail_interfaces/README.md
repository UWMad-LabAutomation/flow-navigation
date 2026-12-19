# robot_rail_interfaces

Messages, actions and a service for the vertical rail and for passing the robot
between navigation and manipulation. Used by `rail_controller`, `mode_manager`
and `dock_manager` in `robot_navigation`.

| Interface | Purpose |
| --- | --- |
| `msg/RailState` | Beam-top height above the floor (m), velocity, target, moving flag, owner |
| `msg/RobotMode` | `NAVIGATION` or `MANIPULATION`, and the dock manipulation was granted at |
| `action/MoveRail` | Move the beam top to a height above the floor at a fraction of its 0.10 m/s limit |
| `action/DockAndPrepare` | Drive to a named dock, check travel, set the rail, optionally hand off |
| `srv/Handoff` | Request `MANIPULATION` or `NAVIGATION`; handback needs `arms_stowed: true` |

Topics and names: `/rail/state`, `/robot_mode` (transient local), `/rail/move`,
`/dock_and_prepare`, `/robot_mode/handoff`. Nothing here is tied to Gazebo, so a
hardware rail adapter can implement the same interfaces. No arm joint state is
defined: `arms_stowed` is the caller's statement.
