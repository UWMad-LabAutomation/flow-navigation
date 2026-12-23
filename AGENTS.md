# FLOW navigation

Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic · Python 3.12. Simulation only.
Jetson Thor and Pi are targets. Never invent hardware values or claim hardware validation.

## Work efficiently

- Edit only on explicit request. Name proposed files and reasons first. Preserve
  user edits and private assets. Get explicit approval before deleting, moving,
  renaming, running destructive commands or publishing.
- Start with `git status -sb`, scoped `git ls-files` and targeted `rg`. Read only
  relevant sections. Bound time and output. Skip build/install/log, caches,
  third_party, lab_twin, generated grids and Progress_Reports unless needed. Never
  dump grids, clouds or binaries. Keep replies brief and summarize results.
- Prefer the smallest test that verifies the change. Expand only for affected
  dependencies, integration risk or explicit requests. Avoid repeating checks.
- Follow adjacent Python/ament and C++ style, Apache-2.0. Leave vendored BSD
  code and upstream sources read-only. Update README.md for changed commands
  or status. Record simulation evidence in Progress_Reports/.

## Commands from workspace root

`./flow` sources Jazzy. Use `./flow check`, `./flow build [package]`,
`./flow test [package]`, `./flow debug-build`, `./flow maze|lab|slam|isaac|follow|depth`.
Use `./flow dock1` through `./flow dock4` in a running height-aware lab.
Rebuild C++, metadata and new installed files. For manual ROS commands source
`install/setup.bash`. Use one launch per ROS domain. Keep interactive and
performance checks visible. Coordinate before stopping a user's launch.

## Constraints by task (src/robot_*)

- Geometry and simulation. Keep description/urdf/flow_base.urdf.xacro and
  simulation/worlds/flow_base.sdf consistent. Preserve the 0.54 m square base,
  folded travel envelope and provisional inertias. Lab defaults to swerve,
  lab_twin and full collisions. Maze and `./flow slam` default to Mecanum. Import
  private models via scripts. Never commit private meshes or generated lab
  output. Verify Fuel licenses for worlds/props/ and credit in CREDITS.md.
  Keep windows solid, open rooms 0.8 m passable and walkers outside the mill.
- Sensing. Gemini 335L for navigation, D405s for manipulation. Lab uses
  robot_gpu_camera with CUDA (`./flow setup-gpu`) or CPU fallback. Verify
  the first CUDA frame separately from GUI rendering.
- Navigation. Maze defaults to Hybrid A*, lab to Omni. Respect blind spots,
  never clear missing returns as free, prefer forward transit. Preserve Twist
  smoothing → planar limiter → collision monitor → /cmd_vel, 0.63 m/s combined
  cap, lower lab limits, acceleration limits and stale stops. One TF owner
  per edge. Sim EKF fuses wheel velocity and gyro. Isaac consumes visual
  odometry and the flat odom-frame nvblox slice without starting a drive.
  Future height checks need 3D nvblox data beyond the 2D slice.
  Initialize AMCL at spawn unless SLAM or an external
  localizer owns map → odom. A grid alone cannot localize. Swerve
  uses one isolated i2rt client on loopback. Keep ROS NumPy separate.
- Only static height-aware lab Omni enables /dock_and_prepare and /rail/move
  (beam-top metres, ≤0.10 m/s). Refuse unknown clearance. /robot_mode/handoff
  requires stopped and localized at dock, idle rail, clear stroke and inactive
  navigation. Hold base during manipulation. Handback requires caller-confirmed
  arms_stowed. Separate 1.302 m raised transit from the 0.88 m example. Gazebo
  takes joint position. Pi requires one sender, velocity adapter and timeout zeros.
- Before tuning or hardware work check README.md “Next steps” and relevant
  sections of Progress_Reports/lab_sim_to_real_2026-12-23/results.txt.
