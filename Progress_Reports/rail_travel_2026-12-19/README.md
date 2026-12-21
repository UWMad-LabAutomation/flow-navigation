# Vertical rail travel, handoff and tight-gap turns

Headless lab simulation used isolated ROS domains 171–176, CPU camera,
wheel/IMU fusion, AMCL, Omni and MPPI. Measurements came from Gazebo
and clearance checks. No visible, real-time or hardware validation.

## Height reference

**Current `position_m` means beam-top metres above the floor.** Early tests
used stroke from the bottom. Their 0.88 m stroke put the holder bottom
near 1.29 m. The early docking and blocked-travel tests were never repeated
with floor heights.

In a later `dock1` run, the beam rose from 1.098 m to **1.302 m transit**.
After reaching the placeholder dock and rechecking clearance, it lowered
to 0.877 m against a **0.88 m manipulation target** with 1 cm tolerance.

## Model and safeguards

`linear_rail` moves `rail_carriage` with holder, arms and grippers. Mast and
head camera remain fixed. Regeneration preserved 58 visual and collision
poses. Joint zero is 0.75 m up the 1 m stroke. The carriage adds 21.2 kg
to the provisional 80 kg base. Stability remains unassessed.

Navigation ownership, nearly stopped base, fresh rail state and clear swept
heights are required. Motion checks static geometry and live lethal cells
throughout the move. Monitor bands track the rail and arms. The speed cap
is 0.10 m/s with provisional 0.05 m/s² acceleration.

Manipulation requires a named dock, localization, stopped base, idle rail,
clear full stroke and inactive navigation. The limiter then holds zero.
Handback needs caller-confirmed `arms_stowed: true`. No arm feedback exists.

Gazebo tracks joint position. The I2RT driver instead commands motor
speed and calibrates metres per radian during startup.

[Recorded measurements](results.json) cover the simulated trials.

## Results

- Workspace tests passed 128 checks with two skips.
- The 0.58 m padded deck had only Y=−0.90 to −0.75 m at 116° between
  mill and bench. Failures at −0.912 and −0.915 m came from turning inside
  the gap. Holding heading while sliding allowed turns where space permitted.
- From (0.48, −0.85) to (0.32, −0.92) m, all 128 heading pairs with blocked
  blended turns produced independently clear paths. Original headings were
  unknown. Headings were sampled every 15°. The previous build was not replayed.
- Mill center, Drive end and Return allowed full stroke. `mill_center`
  handoff succeeded. PID tracking peaked at 0.1059 m/s over 0.25 s windows
  during a 0.9 to 0.3 m move. This exceeded the commanded profile.
- At (0, −0.7) m, yaw 90°, stroke 0.75→0.6 m hit
  `mill_static_collision_777`. Travel to 0.9 m succeeded. Invalid 1.5 m,
  off-dock handoff, unstowed handback and manipulation rail goals were refused.

The e-stop sign clearance depends on the imported geometry. The
controller cannot detect an unseen operator. Live obstacles appearing
mid-move require a fresh local costmap.

AMCL stop errors of 6–8 cm leave fine alignment unproven. Unseen hazards
and delayed costmap updates limit protection. Hardware requires a calibrated
velocity adapter.
