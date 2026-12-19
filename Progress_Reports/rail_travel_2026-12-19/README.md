# Vertical rail travel, handoff and tight-gap turns

Simulation only. Runs used the lab launch with `gui:=false use_rviz:=false`
(CPU camera, wheel/IMU fusion, AMCL, Omni planner, MPPI) on isolated ROS
domains 171 to 176, so **no visible Gazebo or RViz check and no real-time
measurement** were made. Gazebo and the clearance code supplied all
measurements. No physical robot, Orbbec driver or I2RT base was involved.

## What changed

- The lab-twin rail is now a prismatic `linear_rail` joint. The holder, both
  arms and their grippers ride on `rail_carriage`; the mast and head camera
  stay fixed (in the lab-twin URDF the head camera is mounted on the mast).
  Regenerating `travel.xacro` and `manipulation.xacro` kept all 58 visual and
  collision poses identical to the earlier files. Joint position 0 is the
  exported travel pose, 0.75 m up the 1.0 m stroke.
- Rail speed is limited to **0.10 m/s** (the elevator maximum with its rails is
  0.3 m/s). Acceleration, 0.05 m/s², is provisional. The i2rt repository gives
  no rail speed in m/s: its driver commands motor rad/s and converts with a
  `meters_per_rad` found during startup calibration.
- `rail_controller` moves the rail along a speed- and acceleration-limited
  profile in simulation time. It refuses a move unless navigation owns the
  robot, the base is nearly stopped, the rail state is fresh, and the swept
  height range is clear of the lab (static geometry plus lethal live costmap
  cells). It re-checks while moving and stops if travel becomes blocked.
- The collision monitor's rail and arm height bands follow the lift through
  dynamic parameter updates.
- `mode_manager` and `dock_manager` add the handoff. Manipulation is granted
  only from a stop inside a named dock, with no active Nav2 goal, an idle rail
  and clear full-stroke travel. Handback requires `arms_stowed: true`; no arm
  joint state exists in this checkout, so that is the caller's statement. In
  `MANIPULATION` the velocity limiter outputs zero.
- The planner now keeps its start heading while sliding and turns where the
  body has room, instead of blending the turn across a gap.

## Why the mill-bench goals failed

The deck is a 0.58 m padded square. Between the mill and the bench plate
(Y = -1.30 m) its centre may sit anywhere in a 0.35 m band when aligned with
the aisle, but in only about 0.15 m while mid-turn at the failing 116° heading
(Y -0.90 to -0.75 m). The failing poses were at Y = -0.912 and -0.915 m.
The lattice plans with a 0.36 m core footprint, so its paths turned inside the
gap, and the full-body check afterwards rejected them with no retry.

## Measurements

| Check | Result |
| --- | --- |
| Workspace tests | 128 passed, 0 failed, 2 skipped (copyright checks that were skipped before) |
| Planner replay, (0.48, -0.85) to (0.32, -0.92) | 128 start and goal heading pairs (15° steps) have valid end poses but a blocked direct blended turn. The planner returned a path for all 128 and a separate clearance check found none of them blocked. I did not run the previous planner build, and the headings in your log are unknown |
| Static full-stroke check | The Mill center, Drive end and Return goals all allow the full 1.0 m rail stroke |
| Dock sequence | `mill_center`, rail to stroke 0.88 m (not a floor height: it put the holder box bottom at about 1.29 m), handoff: succeeded (rail settled within 1 cm) |
| Peak rail speed | 0.1059 m/s over 0.25 s windows during a 0.9 to 0.3 m move. The profile itself is capped at 0.10 m/s, so the excess is tracking dynamics of the simulated PID |
| Blocked travel | Spawned at (0.0, -0.7), yaw 90°: a move from 0.75 to 0.6 m was refused (`Rail intersects mill_static_collision_777`); 0.75 to 0.9 m succeeded |
| Ownership | Rail goal refused in `MANIPULATION`; velocity limiter output was zero; handoff away from a dock refused; handback without `arms_stowed` refused |
| Invalid request | A rail goal of 1.5 m was rejected |

## Correction after the first report

The checks above sent `position_m: 0.88` as a *stroke* value, which put the rail
far above the mill feed table. `position_m` now means the height of the top of
the arm-mount beam (the lab-twin rail-holder box) above the floor, so 0.88 is
what the manipulation developer described. The earlier dock-sequence and
blocked-travel results used stroke values and were not repeated with heights.

## dock1 transit and drop

Headless run: with the rail lowered to a 1.098 m beam top, `dock1` raised it to the 1.302 m
transit height, drove to the placeholder pose, re-checked travel and lowered the beam top to
0.877 m (goal 0.88 m, 1 cm tolerance). The pose is a placeholder.

## Open limits

- The dock poses in `config/lab_docks.yaml` are the validated navigation goals,
  not measured sample-feeding positions. AMCL's 6 to 8 cm stop error means
  fine alignment before docking is still unproven.
- The e-stop sign is only as good as the lab-twin geometry. Rail motion is
  checked against static geometry and lethal costmap cells, not against
  unobserved objects or the operator.
- The simulated carriage adds 21.2 kg from the lab-twin link masses on top of
  the provisional 80 kg base mass. Stability across rail heights is unassessed.
- Hardware needs a separate adapter: the I2RT driver commands the rail by
  velocity and calibrates its position scale at startup.
- A live-obstacle appearing mid-move depends on the local costmap updating.
