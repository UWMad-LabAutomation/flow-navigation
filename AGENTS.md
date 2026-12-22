# FLOW navigation

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, Python 3.12. Simulation only.
Jetson Thor compute and Raspberry Pi control are targets. Never present
simulation as hardware validation.

## Working agreement

- Modify files only on explicit request. Explain proposed files and reasons
  first. Get explicit approval before deleting, moving, renaming, running
  destructive commands or publishing. Preserve user edits and private assets.
- Inspect only relevant packages. Start with `git status -sb`, `git ls-files`
  and targeted `rg`. Bound output and timeouts. Skip `build/`, `install/`,
  `log/`, caches, `third_party/`, private `lab_twin/` trees, large maps and
  `Progress_Reports/` unless necessary. Never dump grids, clouds or binaries.
- Follow neighboring Python/ament and C++ conventions and Apache-2.0 licensing.
  Keep vendored BSD code and upstream lab-twin read-only. Update `README.md`
  for changed commands/status. Store simulation evidence in `Progress_Reports/`.

## Source map under `src/` (`robot_` prefix)

- `description/urdf/flow_base.urdf.xacro` owns frames and geometry;
  `simulation/worlds/flow_base.sdf` owns contacts and approximate Mecanum drive
  (1 ms default step). Keep consistent; import private models via scripts.
- `simulation/robot_simulation/` owns `sensor_configuration.py`,
  `maze_generator.py`, `lab_scene.py` (sets 5 ms / 200 Hz lab physics) and
  `hallway.py`.
  The expanded MSE lab is `layouts/mse_lab_approx.yaml` (plan metres, east/north,
  origin at the lab door, rotated 90° onto the unchanged mill room) built by
  `layout.py` (walls, chamfers, windows, doors, tile floors, ceilings), `props.py`,
  `furnishing.py`, `fitout.py` and `person.py`/`person_walker.py` (0.6 m/s person
  walking the `routes` loop, never inside the mill room). Furniture in sealed rooms
  is visual only; open rooms use box collisions, kept 0.8 m passable (tests check
  this). Windows are solid to rays and costmaps. Launch args: `shadows`, `people`,
  `furnishings`, `ceiling:=false` (no ceilings), `show_ceiling:=true` (roof all). `cpu_camera` (`CpuCamera.cc`, `BatchRays.cc`) batches rays on
  a per-exposure Bullet snapshot when `camera_batch:=true` (lab default; falls
  back permanently to native Gazebo rays on unsupported geometry). Currently
  rebuilds mesh BVHs each exposure and casts in `PreUpdate` (1 physics step
  before `PostUpdate` timestamps). Gemini 335L `PointCloud2` → `camera_to_scan`
  → `/scan`; D405s are for manipulation.
- `state_estimation/config/ekf.yaml` fuses wheel velocity + gyro for `/odom`
  and `odom → base_footprint`. AMCL or `slam_toolbox` owns `map → odom`.
  Initialize AMCL at spawn; a grid alone cannot localize.
- `navigation/launch/navigation_launch.py` starts Gazebo + Nav2 (`map:=`
  required, optional `controller_overrides`). `maze_navigation_launch.py`
  defaults to Hybrid A*; `lab_sim.py` defaults to Omni + 10 Hz batched camera.
  `nav2_flow_params.yaml` sets base limits (MPPI `ay_min: -1.0` vs smoother
  `-0.6`), `nav2_omni.yaml` sets flat Omni (`0.20 m/s`), and `nav2_lab_omni.yaml`
  applies only to static height-aware lab Omni (`vx 0.45`, `vy 0.30 m/s`,
  `PathFollowCritic` `5 / 16.0`, `HeightCritic` `0.05 m / 6.0`).
- `costmap_plugins` owns `ObservedObstacleLayer`, `OmniPlanner` (`bodySearch`
  tries `0.04 m` then `0` margin), and `HeightMap`/`HeightCritic` (binary
  `Near` step cost; runs `blockedAt` twice on `Near`/`Blocked`). `mppi_critics`
  favors forward travel in transit.
- `rail_interfaces` defines contracts. `navigation/robot_navigation/` owns
  `lab_heights.py`, `rail_*` (`rail_controller._sync_monitor` probes
  `collision_monitor` via `list_parameters`, currently without `self.lock`
  across timer/action threads), `dock_manager`, and `mode_manager`. `bringup`
  is a scaffold.

## Commands from workspace root

VS Code, Codex and Claude share `./flow`. Prefer package checks during iteration.

```bash
./flow check
./flow build                 # or ./flow build robot_navigation
./flow test                  # or ./flow test robot_navigation
./flow debug-build           # isolated C++ symbols under .flow-debug/
./flow maze                  # alternatives: ./flow lab, ./flow slam
./flow follow                # chase camera in a running Gazebo window; `stop` ends it
```

`./flow` sources Jazzy. Source `install/setup.bash` for manual ROS commands
(such as `python3 src/robot_simulation/scripts/check_cpu_camera.py --batch`).
Rebuild C++, metadata and new files. Coordinate before stopping a user's
launch. Use one launch per ROS domain. Keep interactive/performance checks visible.

## Invariants

Preserve Twist smoothing → planar limiter → collision monitor → `/cmd_vel`,
0.63 m/s combined cap, acceleration limits and stale-command stops.
Respect camera blind spots. Never clear missing returns as free space.
Keep navigation CPU-oriented and preserve forward preference in transit.
Third-party meshes go in `worlds/props/` only with their Fuel license verified and
credited in `CREDITS.md`; never commit private lab-twin meshes or generated lab output.
Keep the 0.54 m square base, folded travel envelope and provisional
inertias distinct from measured hardware. Never invent hardware values.

Only height-aware static lab Omni enables `/dock_and_prepare` and `/rail/move`
(beam-top metres, 0.10 m/s maximum). Refuse unknown clearance.
Preserve stopped, localized dock handoff via `/robot_mode/handoff`, idle rail,
clear stroke, inactive navigation and base hold during manipulation.
Handback requires caller-confirmed `arms_stowed`. Keep raised transit
(1.302 m) separate from the 0.88 m manipulation example. Gazebo commands
joint position. Future hardware requires a velocity adapter and one sender
for the Pi, with explicit zero on timeout.

Check [README.md](README.md#next-steps), [lab motion checks](Progress_Reports/lab_motion_2026-12-21/README.md)
(baseline 0.82–0.84 RTF, 1.3 cm doorway clearance), and
[linearbot_readiness](Progress_Reports/linearbot_readiness_2026-12-19/README.md)
before simulation tuning or hardware work.
