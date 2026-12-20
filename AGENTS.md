# Robot Navigation Project Context

Last reviewed: 2026-12-19 (the ownership model, vertical rail travel and lab planner changes below). Sections not marked otherwise were last checked 2026-11-09. This file records the implemented simulation,
available evidence, known limitations, and agreed next steps. Simulation
results must not be presented as physical-robot validation.

## Change policy
- Do not modify files unless the user explicitly asks for changes.
- Default to explaining proposed changes first.
- Before editing, summarize which files will be changed and why.
- Do not delete, rename, or move files without explicit approval.
- Do not run destructive commands without explicit approval.

## Environment
- Ubuntu 24.04 in WSL2
- ROS 2 Jazzy
- Workspace: ~/robot_ws
- Nav2
- Gazebo Harmonic
- RViz2
- Python 3.12
- Packages use Apache-2.0
- Vendored third-party pointcloud_to_laserscan 2.0.2 retains its upstream BSD license.

## Robot
- I2RT LinearBot
- FLOW holonomic mobile base
- Powered caster design
- Fully holonomic
- Base communication: CAN
- Max base speed: 0.63 m/s
- User-confirmed base plan dimensions: 0.54 x 0.54 m (2026-11-09).
- Fixed arm rail: 0.10 m along X, 0.75 m along Y, 0.05 m along Z; center (0.20, 0, 1.25) m. Its front face at X=0.25 m is 0.02 m behind the base front. The user-selected upright is 0.20 x 0.15 x 0.945 m in X/Y/Z, centered at (0.15, 0, 0.7525) m; it connects chassis top Z=0.28 m to rail underside Z=1.225 m with front faces flush. The upright dimensions are a modeling choice, not a claim of measured hardware.
- Vertical rail travel: 1.0 m
- Vertical rail speed: up to 0.3 m/s (navigation limits itself to 0.10 m/s)
- YAM arms
- Jetson Thor is the deployment target
- Base and rail dimensions above were supplied by the user. Base height (0.200 m), ground clearance (0.080 m), mass (80 kg), center of mass and box inertias remain provisional. Upper-structure masses are unknown; geometry changes do not validate the mass distribution or stability.
- The URDF describes the chassis, fixed upright/rail and camera. Gazebo wheel/contact geometry is separately defined in `src/robot_simulation/worlds/flow_base.sdf`; the generated world copies upright/rail visual and collision boxes from the URDF. MecanumDrive still approximates the real powered-caster base. Its provisional wheel centers are at X/Y +/-0.19 m, radius 0.08 m and wheelbase/separation 0.38 m, fitting the square base. Future updates must reconcile the URDF and SDF.

## Navigation sensor target
- One Orbbec Gemini 335L depth camera mounted on the front face of the rail, facing robot +X.
- Current axes: X is forward, Y follows the rail's 0.75 m length, Z is up. The base is 0.54 m square.
- Nominal depth FOV is 90 degrees horizontal by 65 degrees vertical, with independent pinhole intrinsics for both angles.
- Default camera reference is (0.275, 0, 1.25) m with zero roll/yaw, preserving a 0.025 m standoff ahead of the rail's front face to avoid occluding downward rays. This exact mounting offset and centered 0.027 x 0.124 x 0.029 m enclosure are approximations; hardware optical-center extrinsics require calibration.
- Camera IMU fusion defaults to use_imu:=true. Gazebo's physics IMU shares the camera mount pose and requests gyro/accel at 100 Hz without rendering. Simulation publishes /camera/imu with unavailable orientation and explicit noise covariance; no absolute simulator attitude enters navigation. use_imu:=false restores the wheel-only simulation bridge.
- camera_pitch:=auto puts the lower edge of the view on the ground 1 m beyond the 0.27 m base front edge. At the default mount and 65-degree vertical FOV this is about 18.98 degrees down. Height, both FOVs, resolution, frame rate, and ground distance are adjustable.
- Upright, rail and camera are fixed in simulation; camera pose overrides do not animate or reposition the rail. Auto pitch is a launch-time calculation, not an actuated camera tilt or elevator model.
- Gazebo sensing is the CPU camera only; the lidar and rendered-camera modes were removed on 2026-12-19. Launch files share the camera mount pose with the URDF.
- The CPU camera uses the robot_cpu_camera Gazebo system and DART/Bullet physics ray queries against current collision geometry, including inserted/moving objects. It publishes synthetic PointCloud2 through the existing depth_points_bridge and /scan only through camera_to_scan. No rendered depth sensor, lidar sensor, depth images, or CameraInfo are active.
- CPU sampling defaults to 80x45 rays at camera_fps (30 Hz requested simulation time), adjustable with camera_ray_width/camera_ray_height. This is separate from the real camera's 1280x800 image profile. It approximates coverage and occlusion; sparse rays and ideal collision geometry do not reproduce all Gemini detections/noise/holes.
- CPU world generation replaces the ground-plane collision with a 0.2 m slab whose top is the original plane and whose X/Y extent matches the visible floor (100x100 m by default). This avoids inaccurate raised-floor ray hits from DART's internal 2100 m plane box. Source SDF and visuals are unchanged; larger worlds need appropriately sized floor collisions.
- The simulation requests 30 Hz with 0.25-6.0 m simulation depth clipping chosen from Orbbec's ideal range, not the advertised maximum range. Minimum depth depends on the hardware disparity/profile setting. camera_fps adjusts the simulation; actual throughput depends on transport capacity. colcon.meta builds the scan converter in Release mode. Sources: https://store.orbbec.com/products/gemini-335l and https://www.orbbec.com/wp-content/uploads/2025/06/Gemini-330-series-Datasheet-V1.6.pdf.
- `scripts/check_cpu_camera.py` checks CPU ray geometry/occlusion.
- Simulation launches use a fresh GZ_PARTITION unless explicitly supplied and bridge the selected world's clock to ROS /clock. gui:=false runs without a rendering backend; GUI/RViz displays still render when enabled.
- Interactive use requires gui:=true so the user can inspect the world and insert obstacles. Keep it true in final run commands and performance validation; do not use headless mode as a solution to poor interactive performance.
- On GPU-capable WSL, Gazebo/RViz automatically select Mesa D3D12 graphics unless the user explicitly selects a driver/software rendering. This is launch-local environment configuration; navigation, EKF and CPU camera remain CPU-based. Native Linux/Jetson driver selection is untouched.
- Generated mazes combine adjacent occupied cells in each row into equivalent wall boxes, reducing rendering/physics geometry without changing the map or wall coverage. Visible-GUI seed 1400869175 checks improved from about 0.34 to 0.60 real-time factor; full real-time speed is not established.
- Planned physical sensing is Gemini 335L -> Orbbec ROS driver -> PointCloud2 -> camera_to_scan -> /scan -> Nav2. No physical Orbbec bringup launch is present; hardware driver integration/calibration must not be reported as tested here.
- Transform depth points into level camera_scan_frame at Z=0.22 m and retain points 0.10-1.35 m above ground, including rail-height obstacles. Missing returns remain unknown; do not clear unseen areas as free space.

## Navigation Architecture
- Use Nav2 as the navigation framework.
- Current launches use a saved/generated occupancy map from map_server and AMCL for map -> odom. SLAM integration is upcoming; it does not currently replace AMCL in these launches.
- robot_state_estimation uses robot_localization EKF to fuse wheel vx/vy/yaw rate and all camera gyro axes, transformed into the base frame. It publishes /odom and owns odom -> base_footprint; the URDF connects base_link. The raw Gazebo odometry TF is not bridged while fusion is enabled. AMCL still owns map -> odom.
- Gemini 335L's six-axis IMU has no absolute map position/yaw reference. Only gyro measurements are fused; camera orientation and acceleration are excluded to avoid gravity/elevator/arm-motion artifacts. The Orbbec driver uses enable_sync_output_accel_gyro:=true for /camera/gyro_accel/sample; remap the EKF's IMU input and use the driver's calibrated optical-frame TF. Camera extrinsics, covariances and wheel uncertainty need hardware calibration.
- IMU fusion improves short-term odometry; it does not replace AMCL or remove its initial-pose requirement. Keep one publisher for each TF relationship. A future SLAM mode should own /map and map -> odom while EKF retains odom -> base_footprint.
- Nav2 outputs geometry_msgs/Twist commands.
- The robot's 10 degrees of freedom (6-DOF arm, 3-DOF base, 1-DOF rail, plus 1 for the gripper) are intended to be controlled through the user's unified Python API, run on the Jetson Thor and sent over ethernet to the Pi that executes commands. That API is not in this checkout and has not been read. The sim rail controller sets joint positions through Gazebo; the hardware rail takes velocity commands in m/s, so it needs a separate velocity-based adapter behind the same `/rail/move` interface. Nothing of this is implemented or validated here.
- A physical ROS 2 bridge is intended to convert /cmd_vel into I2RT FlowBaseClient commands. No robot_base_bridge source package or complete physical bringup launch is present in this checkout; do not claim it is delivered or validated here.
- Ownership is explicit. In NAVIGATION mode (the default) navigation owns the base (vx, vy, yaw rate), the vertical rail and the arm posture. VLA/manipulation gets the rail and arms only through an initiated handoff (`/robot_mode/handoff`, `to: MANIPULATION`), granted only from a stop inside a named dock with no active Nav2 goal, an idle rail, good localization and clear full-stroke rail travel. In MANIPULATION the base is held still (velocity limiter outputs zero when `gate_on_mode` is set, as in the lab launch) and rail goals from navigation are refused. Handback (`to: NAVIGATION`) requires `arms_stowed: true`; no arm joint state exists in this checkout, so that is the caller's statement, not a measurement.
- Rail speed is limited to 0.10 m/s (the user-confirmed elevator maximum with its rails is 0.3 m/s, and its power draw is large). Acceleration of 0.05 m/s^2 is provisional. The i2rt repository gives no rail speed in m/s: its driver commands motor rad/s and converts with a `meters_per_rad` found during startup calibration. Rail goals and reports (`/rail/move` and `/dock_and_prepare` `position_m`, `/rail/state`, dock `rail_range`) are the height above the floor of the top of the arm-mount beam, taken as the top of the lab-twin rail-holder box (1.302 m at the travel pose; reachable 0.562 to 1.542 m). Internally and for the i2rt driver the rail uses stroke (metres above the lower limit, 0 to 1.0): stroke = height - 0.552. The reference is the model box, not a measured surface. The manipulation developer puts the top of the beam at 0.88 m about 17 cm below the mill feed table; that table height and other task heights are not yet measured or encoded; do not invent presets.
- The lab model's rail is a prismatic `linear_rail` joint; joint position 0 is the exported travel pose at 0.75 m up the stroke. The holder, arms and grippers ride on `rail_carriage`; the mast and the head camera stay fixed (in the lab-twin URDF the head camera is mounted on the mast). Regenerating the local model kept every lab-twin pose and mesh unchanged. Nothing from lab-twin is edited; the importer only groups the same parts into a static and a lift-carried macro.
- `rail_controller` (action `/rail/move`) steps a speed- and acceleration-limited profile in simulation time. It refuses unless navigation owns the robot, the base is nearly stopped, the rail state is fresh, the collision monitor's rail/arm height bands can follow the lift, and the swept heights are clear of static lab geometry and lethal live costmap cells; it re-checks while moving. `dock_manager` (action `/dock_and_prepare`) runs: check dock, raise the rail to the transit height (default the travel pose, beam top 1.302 m), navigate, align, re-check at the actual pose, lower the rail to the dock's `rail_height_m` (dock1: 0.88 m beam top), optionally hand off. dock1 is the mill feed table dock; its pose is a placeholder (same as mill_center). Dock poses in `config/lab_docks.yaml` are the validated navigation goals, not measured sample-feeding poses; replace them. Fine alignment before docking is unproven (AMCL stop error was 6 to 8 cm).
- Real-robot SLAM consequences (user plan: Isaac ROS SLAM publishing a 5 cm 2D occupancy grid). Not implemented. (1) Dock poses are map-frame coordinates; a SLAM map is rebuilt each session, so docks must be taught per map or defined relative to the mill (fiducial or landmark). (2) A 2D grid has no height, but rail, arm and deck clearance currently come from the lab-twin 3D geometry (`height_map.txt`, generated with a fixed map origin and size that HeightMap and the planner require to match the live costmap exactly). On the robot, rail clearance needs a height-aware live source such as the Gemini depth cloud. (3) `mode_manager` reads `/amcl_pose` covariance; with SLAM it needs the SLAM pose and covariance, and SLAM must own map -> odom instead of AMCL.
- The Omni planner holds the start heading while sliding and turns where the whole body (deck, rail, arms by lift height) has room. HeightMap and HeightCritic take the live `linear_rail` joint position from /joint_states and check moving components at the heights they reach; until a position is known they check the whole stroke.
- Since 2026-12-19 the Omni planner falls back to a full-body x/y/heading search (`body_search.hpp`) when its other paths would clip. It never moves the rail. Checked by unit tests and headless path requests from dock 1; visible driving is for the user to confirm. Height-check component names: Base (chassis platform), Elevator, Rail, arms, head.
- Since 2026-12-19 `ObservedObstacleLayer` merges a scan mark only after two consecutive scans and never beside a static map obstacle. Cause: single CPU-camera ray hits in open air and walls smeared one cell by AMCL error became lethal cells of unknown height that closed routes. Headless replay of eight goals left stray cells after one leg only (localization offset of about 10 cm). Behavior with real Gemini noise is untested.
- Keep navigation CPU-oriented where practical so GPU resources remain available for VLA and SLAM.
- Default global planning uses SmacPlannerHybrid (forward Dubins, 72 heading bins, 0.4 m minimum path radius), matching normal forward camera-guided travel. Hybrid A* is curvature constrained and does not plan pure sideways motion.
- Both costmaps conservatively project the fixed base/rail/camera envelope: X [-0.27, 0.30] m, Y [-0.375, 0.375] m, with 0.02 m padding. The forward critic probes from X=0.32 m with lateral half-width 0.425 m. Future arm or camera poses outside this envelope require corresponding footprint changes.
- Default local control uses CPU-based MPPI Omni, a 2.4 s horizon and 1000 trajectories. Forward and lateral limits are 0.63 m/s, reverse is 0.10 m/s and yaw is +/-0.8 rad/s. PathAngle/PreferForward and path-orientation scoring turn the robot toward its route. Twirling weight is reduced to 0.5 so necessary heading changes are allowed.
- robot_mppi_critics/ForwardTravelCritic penalizes body-lateral travel outside a 15-degree forward cone on clear paths (weight 60). It relaxes that preference (weight 4) only for a known forward obstacle within 1.5 m while facing the route within 0.5 rad. This is optimizer scoring, not post-controller clipping. Normal clear-path travel should face forward; Omni sidesteps remain available for avoidance and small corrections.
- The velocity chain is cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed -> planar_velocity_limiter -> cmd_vel_limited -> collision_monitor -> cmd_vel. The limiter caps total translation hypot(vx, vy) to 0.63 m/s, including diagonals, and sends zero on stale/nonfinite commands. Maximum speed is a ceiling, not a guarantee near obstacles/goals.
- AMCL uses 0.05 m/rad update thresholds, and low simulation odometry noise (alpha1/3=0.0002, alpha2/4/5=0.00005); `nav2_flow_params.yaml` currently sets `laser_model_type: likelihood_field` with no beam skipping. The inserted-obstacle validation passed after this adjustment; recalibrate before hardware use. Camera-derived /scan remains the localization input.
- NavigateToPose keeps a valid global path and replans on blockage or a changed goal. Both default navigation behavior trees recover using costmap clearing, waiting and slow backup; Spin recovery is removed. Global inflation radius 1.50 m and Hybrid A* cost_penalty 2.0 favor clearance in 2.5 m corridors.
- The forward camera has side/rear blind spots during holonomic travel. Camera-only sensing does not establish safe full-speed movement in unobserved directions. Recent long-maze runs showed AMCL drift; changing planners/controllers does not fix localization or slow simulation time.
- `src/robot_navigation/scripts/validate_holonomic_navigation.py` tests three Hybrid A* paths and three actual navigation goals, optionally with `--dynamic-obstacle`. Ground truth is used only for checking results. Full-maze reliability remains open.
- Long-maze planning is an open issue: seed 3851856309 produced repeated "exceeded maximum iterations" failures with the current 1,000,000-iteration / 5 s settings. A goal approximately 12.5 m away geometrically requires about 198 m through corridor cell centers. The grid-only route check is not a proven drivable path. Test these cases before declaring Hybrid A* reliable on arbitrary mazes; a missing global path prevents MPPI path following.
- RViz launch default is robot_navigation/config/flow_navigation.rviz: TopDownOrtho, near clip 0.01, target <Fixed Frame>, scale 18, angle -1.5725, X=0, Y=0.

## Packages
- robot_description: URDF/Xacro, meshes, frames
- robot_simulation: Gazebo worlds and simulation
- robot_cpu_camera: rendering-free Gazebo camera approximation using physics ray casting
- robot_state_estimation: common CPU wheel/IMU EKF configuration and standalone launch
- robot_mppi_critics: forward travel preference inside the MPPI optimizer
- robot_costmap_plugins: observed-obstacle layer, height-aware critic and Omni planner
- robot_navigation: Nav2 config, BTs, planners/controllers; rail_controller, mode_manager, dock_manager, rail_clearance and rail_motion for rail travel, docks and handoff
- robot_rail_interfaces: RailState and RobotMode messages, MoveRail and DockAndPrepare actions, Handoff service
- robot_base_bridge: planned I2RT base interface; source absent in this checkout
- robot_bringup: package scaffold; no implemented top-level hardware launch
- third_party/pointcloud_to_laserscan: vendored camera-cloud-to-scan converter; upstream BSD license retained

## Completed work and evidence

| Work | Implemented result and verification |
| --- | --- |
| Simplified robot model and simulation | User-confirmed square base and fixed rail dimensions added 2026-11-09, with connecting upright, consistent URDF/generated Gazebo geometry and conservative Nav2 footprint. Mass/inertia, wheel approximation and exact camera mount remain provisional. |
| Gemini 335L simulation profile | Replaces the prior D435i defaults with nominal 90 x 65 degree FOV, 1280x800 profile, 0.25-6 m clipping and a fixed rail mount. Earlier progress reports remain evidence for their original D435i model only. |
| CPU camera-to-scan integration | Physics rays sample current collision geometry, including inserted objects, and publish synthetic PointCloud2 through the existing scan converter. No LiDAR or rendered depth sensor runs. Geometry, clipping and occlusion checks are provided. |
| Hybrid A* planning | SmacPlannerHybrid forward Dubins configuration and footprint-aware path checks. Four start/goal pairs passed in a custom Gazebo obstacle map (planning only). |
| Holonomic MPPI | Omni sampling, forward-travel preference critic, trajectory/acceleration tuning, total-speed limiter and spin-free recovery trees. Controlled navigation with an inserted obstacle passed with Gazebo and RViz visible. |
| IMU and odometry | Simulated camera IMU, covariance preparation, wheel/gyro EKF, single odometry TF owner, bias/fusion checks and timestamp-matched truth comparisons. A 24.035 s simulation test measured EKF maximum errors of 9.03 mm and 0.116 degrees; these are not hardware calibration results. |
| GUI and simulation performance | WSL D3D12 selection for visible interfaces, equivalent maze-wall box merging, and camera/scan timing checks. Same-seed short-window real-time factor improved from about 0.34 to 0.60. |
| Vertical rail travel and handoff (2026-12-19) | Prismatic lift joint in URDF/Gazebo, 0.10 m/s rail controller, lift-aware height map, planner, critic and collision monitor, named docks, mode manager and handoff, and a heading-holding turn fix for the mill-bench gap. 128 workspace tests passed (2 copyright checks skipped). Headless simulation checks only: no visible Gazebo/RViz, real-time or hardware result. Evidence in `Progress_Reports/rail_travel_2026-12-19/`. |
| Documentation and evidence organization | Package READMEs, progress report, source validation scripts, path/IMU/navigation JSON and screenshots. Planning evidence was moved out of src into Progress_Reports at the user's request; use its current location in links. |

Reports from before 2026-12-18 were removed on 2026-12-19 and remain in git
history. Results they recorded used earlier robot geometry.

Historical roadmap entries marked the physical bridge and real-base driving
as done. Their implementation/evidence is not present here. Preserve that
distinction instead of assuming hardware readiness from the old checklist.

## Agreed future steps

The 2026-11-09 base and rail dimensions and user-selected upright are incorporated. Remaining physical
measurements and observed behavior are still required before replacing the
provisional heights, wheel geometry, masses or inertias with hardware claims.

| Task | Owner / listed effort | Prerequisite and deliverable |
| --- | --- | --- |
| Complete measured robot model | ZG / 3 | Base plan and fixed rail geometry updated. Obtain remaining chassis height/clearance, caster geometry, upright cross-section, precise camera mounting and mass/COM measurements. Reconcile the URDF and Gazebo SDF and inspect in RViz. |
| Validate updated robot model and physics in Gazebo | ZG / 3 | After the measured model update: test forward/lateral motion, turning and obstacle clearance using updated geometry/inertias. Adjust Nav2 footprint, velocity/acceleration limits and motion parameters where measurements justify it. Deliver a short visible Gazebo demonstration. |
| Integrate SLAM | Upcoming; can progress alongside measurements | Connect the selected SLAM/map pipeline to Nav2, establish /map and map -> odom ownership, and provide a launch mode that avoids simultaneous AMCL/SLAM TF publishers. An OccupancyGrid publisher alone does not provide localization. Validate mapping, map alignment and navigation/replanning with live obstacles. No SLAM provider is selected as completed here. |
| Complete physical bringup and calibration | After required hardware information/integration is available | Wire Gemini 335L point cloud and IMU through the Orbbec driver, measured camera/elevator TF, wheel odometry and the FLOW CAN command bridge using real time. Calibrate covariances, footprint, speed limits and stop behavior before claiming sim-to-real validation. Existing simulation launch files always include Gazebo. |
| Include moving rail and YAM arms | Later | The fixed rail/upright boxes are present; articulated rail motion and arms are not. Add measured arm geometry, joints, collisions and changing sensor transforms; assess the occupied envelope and mass distribution across configurations. The rail now moves in simulation and the navigation/manipulation handoff exists; arm articulation, arm joint state and a hardware rail adapter do not. Validate the combined robot after integration. |

Measurement/observation notes should include chassis and caster dimensions and
positions, camera pose at lowered/raised elevator positions, actual wheel/base
odometry frames and rates, movement directions, speed/acceleration, turning
behavior, mass/COM information where available, and rail/arm clearances. Record
unknowns explicitly. Powered-caster behavior must be compared with the current
MecanumDrive approximation.

Continue investigating long-maze search limits, AMCL/map alignment, scan/TF
timing and visible simulation throughput. Preserve camera-only sensing and
forward-preferred normal travel while testing fixes. Keep runtime evidence in
Progress_Reports and distinguish measured outcomes from planned changes.

## Launch and documentation conventions

- The root `README.md` is the GitHub entry point for this repository. Keep its setup, commands, status and roadmap consistent with actual source and evidence.
- Normal WSL simulation: `ros2 launch robot_navigation maze_navigation_launch.py camera_fps:=10 use_imu:=true gui:=true use_rviz:=true` from a sourced workspace. Empty seed generates a new maze; an explicit seed reproduces it.
- Stop the previous launch before starting another in the same ROS domain. GZ_PARTITION isolation does not isolate ROS topics. Use Ctrl+C on the owning launch; avoid broad kill commands that stop unrelated Python/Node/VS Code processes.
- Set AMCL's initial pose at the known spawn before sending navigation goals. IMU/EKF does not initialize absolute map pose. Startup/reset TF warnings and a global-planner search failure are separate diagnoses.

## Active tasks (added 2026-12-19)

Branch: `12-19-2026-lab_sim-launch`. Goal: everything ready to put on the
Jetson Thor. No physical robot access yet. The Jetson runs compute and sends
`cmd_vel` to the onboard Raspberry Pi. Robot: I2RT LinearBot with YAM Pro arms.
Do the tasks in this order. Task 1 is done. Findings for tasks 2 to 5 come from
reading source and documentation and are untested.

### 1. Clean up old code (done 2026-12-19)
Removed with the user's approval: lidar mode, rendered-camera backend and its
patch and scripts, upright-arms `manipulation` model, reports from before
2026-12-18, and local `test_package`/`package_name` leftovers. The maze sim,
Hybrid A*, Omni planner, simple model and check scripts stay.
`navigation_launch.py` now requires `map:=`.
Verified: 155 tests, 0 failures, 9 skipped; lab and maze launches reached
active headless. No visible Gazebo/RViz or navigation-goal run.

### 2. Hardware bringup for the Jetson Thor
- `navigation_launch.py` always includes Gazebo. Split the navigation core from
  the simulation, and add a hardware launch using real time.
- One config file for every value not yet known: IP addresses, ports, serial
  numbers, camera pose, speed limits, frame and topic names. Fail at startup on
  a missing value instead of guessing one.
- Gemini 335-series through the Orbbec SDK ROS 2 wrapper (PointCloud2 and IMU)
  into `camera_to_scan` and the EKF. Confirm whether the camera is a 335 or 335L.
- Base bridge from `/cmd_vel` to the Pi, with a command timeout that stops the
  base. Wheel odometry must come back from the Pi to the EKF.
- Velocity-based rail adapter behind `/rail/move` (the sim sends joint positions).
- Check the workspace builds on arm64. Label everything untested on hardware.

### 3. Run navigation on a SLAM 2D occupancy grid
- SLAM output is `nav_msgs/OccupancyGrid` only: no heights.
- The height-aware planner, critic and rail clearance read `height_map.txt`,
  generated from lab-twin geometry with a fixed origin and size that must match
  the live costmap. That does not carry over to a SLAM map. A live height source
  (Gemini depth cloud) or a defined flat-footprint fallback is needed, and rail
  travel must stay refused where clearance is unknown.
- A grid alone does not give the robot pose. Confirm what publishes
  map -> odom; remove AMCL if SLAM does. `mode_manager` reads `/amcl_pose`.
- Dock poses must be taught per map or tied to a landmark.
- Keep developing with the CPU camera at reduced rate and resolution; the
  development PC cannot simulate the full camera.

### 4. Planner switching and a lab-like test map
Switch planners at run time (today one is chosen at launch):
- Hybrid A* for travel between labs (the default).
- Omni planner around the mill and from dock to dock.
- Omni when an unexpected moving obstacle, such as a person, appears.
- Sideways travel through any corridor narrower than 0.8 m. The padded
  configured footprint is 0.66 m along X and 0.80 m along Y, so only sideways
  fits there, with 7 cm to spare per side at 0.80 m and none below 0.66 m.
- When a person appears, do not sidestep: stop, then move toward one end of the
  hallway to clear the way (user decision, 2026-12-19). Turning is not possible
  in a corridor under about 1.04 m (padded footprint diagonal), and the camera
  cannot see behind, so the retreat direction needs a defined rule.
- Sideways travel still cannot see its direction of motion. Resolve before
  hardware use.
- Test map: extend the maze sim with narrow corridors and door frames that
  mimic the lab. Real corridor and door widths are not yet measured.

### Unknown-lab navigation test (added 2026-12-19, simulation only)
`lab_sim.py slam:=true hallway:=true` maps with `slam_toolbox` (scan matching
off), flat footprint, no heights/rail/docks. `slam_toolbox` stands in for the
teammate's cuVSLAM -> nvblox grid script, which is not in this repo yet.
`hallway.py` edits the pinned lab model in memory: door opening plus a 1 m
hallway with four turns. Best headless run passed 6 of 8 goals through all four
turns; another stuck in the doorway. Open: no turning room in 1 m, camera blind
spots (cart at default spawn), planner rejects the start pose in narrow parts.
Details in `src/robot_navigation/README.md`.

Stages for task 4 (agreed to record for future work, 2026-12-19; none built):
1. Switching: load Hybrid A* with forward-facing control (default) and Omni
   together. Omni takes over around the mill, between docks and in corridors
   under 0.8 m. Rail and height checks work only with Omni today and must keep
   working.
2. Test course: add a corridor narrower than 0.8 m and a walking person to the
   sim. The 1.5 m hallway cannot trigger the corridor rule.
3. People: treat something off the map that moves as a person; stop, then move
   out of the way. Proposed, not confirmed by the user: back along the route just
   driven. The camera only detects people in front.

### 5. Navigation/manipulation handoff starter script
- Barebones only: call `/dock_and_prepare` and `/robot_mode/handoff`, wait for
  manipulation, then hand back with `arms_stowed`.
- The manipulation workflow and unified Python API have not been seen. Leave a
  marked placeholder for them.

### User decisions (2026-12-19)
- Camera: Gemini 335L.
- The maze sim stays. Hybrid A* stays as the global planner. Local navigation
  should behave differently from it; the wanted behavior is not yet described.
- `lab_sim.py` conflicts with this: it defaults to `planner:=omni` (a lattice
  global planner), and height checks, rail control, docks and handoff launch
  only with `omni`. They must work with Hybrid A* before it becomes the default.
- SLAM is Isaac ROS cuVSLAM and starts when the robot powers on.

### Base interface (i2rt docs and source on GitHub, read 2026-12-19, untested)
- The Pi runs i2rt's FlowBase server, not ROS. The Jetson needs a bridge using
  `FlowBaseClient(host="172.6.2.20")`, RPC port 11323.
- `set_target_velocity([x, y, theta], frame="local")`; `get_odometry()` returns
  pose and body velocity (source for `/wheel/odometry`).
- The server stops after 0.25 s without commands, but the client resends the
  last command at 50 Hz. The bridge must send zero when `/cmd_vel` goes stale.
- Rail: `with_linear_rail=True`, velocity in m/s, positive up, homes at server
  startup. Its default limit is 0.5 m/s; keep our 0.10 m/s cap.

### SLAM notes (cuVSLAM latest docs, partly summarized, untested)
- cuVSLAM publishes poses, odometry and point clouds, not an OccupancyGrid.
  Which node produces the 2D grid is still unknown.
- It publishes map -> odom and odom -> base by default. Disable the latter
  (`publish_odom_to_base_tf`) while the EKF owns it, and do not run AMCL with it.
- It needs image streams with CameraInfo (stereo by default), not only depth.
  The docs advise turning the RealSense IR emitter off; check the 335L equivalent.
- It can save, load and localize in a map (localizing needs a pose hint). Without
  that, assume the map frame changes each boot and dock poses do not carry over.
- The latest docs target ROS 2 Lyrical; this project is Jazzy. Pick a matching
  Isaac ROS release before integrating.

### Open questions for the user
- Which node builds the 2D grid from the depth camera (see the notes below)?

### Grid source notes (Isaac ROS docs, partly summarized, 2026-12-19)
- The user wants the grid built from the Gemini 335L depth data.
- nvblox lists no `nav_msgs/OccupancyGrid` output. It publishes a 2D distance
  slice for its `nvblox_nav2` costmap plugin, and by default clears map blocks
  more than 5 m away. A saved lab-wide grid would need extra work.
- Current Isaac ROS 5.x docs target Lyrical. An earlier 4.x release probably
  supports Jazzy on Thor; confirm before choosing.

## Current task
Work through "Active tasks" above in order.
Maintain the working CPU-camera, Hybrid A* and forward-preferred Omni MPPI
simulation with the 2026-11-09 base/rail dimensions and Gemini 335L profile while
documenting completed work and open limits. Await remaining measurements before
replacing provisional hardware values. Prepare for
upcoming SLAM integration and eventual YAM-arm/rail integration without marking
either as implemented. Documentation work does not authorize changing runtime
configuration, inventing hardware values or publishing to GitHub.
