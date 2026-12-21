# FLOW navigation

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, Python 3.12. Simulation only.
Jetson Thor compute and Raspberry Pi control are targets. Never present
simulation as hardware validation.

## Working agreement

- Modify files only on explicit request. Explain proposed files and reasons
  first. Get explicit approval before deleting, moving, renaming, running
  destructive commands or publishing. Preserve user edits and private assets.
- Inspect only relevant packages. Start with `git status -sb`, `git ls-files`
  and targeted `rg`. Bound output and timeouts. Skip build/, install/, log/,
  caches, third_party/, private lab_twin/ trees, large maps and Progress_Reports/
  unless necessary. Never dump grids, clouds or binaries.
- Follow neighboring Python/ament and C++ conventions and Apache-2.0 licensing.
  Keep vendored BSD code and upstream lab-twin read-only. Update README.md for
  changed commands/status. Store simulation evidence in Progress_Reports/.

## Source map under src/ (robot_ prefix)

- description/urdf/flow_base.urdf.xacro owns frames and geometry.
  simulation/worlds/flow_base.sdf owns contacts and approximate Mecanum drive.
  Keep them consistent. Import private models via each package’s scripts/.
- simulation/robot_simulation/ owns sensor_configuration.py, maze_generator.py,
  lab_scene.py and hallway.py. cpu_camera casts physics rays. Gemini 335L
  PointCloud2 → camera_to_scan → /scan. D405s are for manipulation.
- state_estimation/config/ekf.yaml fuses wheel velocity and gyro, owning
  /odom and odom → base_footprint. AMCL or slam_toolbox owns map → odom.
  Initialize AMCL at spawn. A grid alone cannot localize.
- navigation/launch/navigation_launch.py starts Gazebo and Nav2 (map:= required).
  maze_navigation_launch.py defaults to Hybrid A*. lab_sim.py defaults to Omni.
  See config/nav2_flow_params.yaml, nav2_omni.yaml, slam_mapping.yaml,
  lab_docks.yaml and behavior_trees/. costmap_plugins owns obstacles, heights
  and Omni planning. mppi_critics favors forward travel with holonomic MPPI.
- rail_interfaces defines contracts. navigation/robot_navigation/ owns
  lab_heights.py, rail_*, dock_manager and mode_manager. bringup is a scaffold.

## Checks from workspace root

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon test
colcon test-result --verbose
ros2 launch robot_navigation maze_navigation_launch.py camera_fps:=10 use_imu:=true gui:=true use_rviz:=true
```

Rebuild C++, metadata and new files. Coordinate before stopping a user's
launch. Use one launch per ROS domain. Keep interactive/performance checks visible.

## Invariants

Preserve Twist smoothing → planar limiter → collision monitor → /cmd_vel,
0.63 m/s combined cap, acceleration limits and stale-command stops.
Respect camera blind spots. Never clear missing returns as free space.
Keep navigation CPU-oriented and preserve forward preference in transit.
Keep the 0.54 m square base, folded travel envelope and provisional
inertias distinct from measured hardware. Never invent hardware values.

Only height-aware static lab Omni enables /dock_and_prepare and /rail/move
(beam-top metres, 0.10 m/s maximum). Refuse unknown clearance.
Preserve stopped, localized dock handoff via /robot_mode/handoff, idle rail,
clear stroke, inactive navigation and base hold during manipulation.
Handback requires caller-confirmed arms_stowed. Keep raised transit
(1.302 m) separate from the 0.88 m manipulation example. Gazebo commands
joint position. Future hardware requires a velocity adapter and one sender
for the Pi, with explicit zero on timeout.

Follow README.md roadmap and linearbot_readiness report before hardware work.
