# robot_description

## Local LinearBot model

From the workspace root, authenticate GitHub CLI for read access to
`UWMad-LabAutomation/lab-twin`. Install NumPy and SciPy before importing.

```bash
source /opt/ros/jazzy/setup.bash
python3 src/robot_description/scripts/import_lab_twin.py
colcon build --symlink-install --packages-select robot_description
source install/setup.bash
```

The importer verifies blobs against a pinned Git tree. Keep the URDF, 22
meshes, D405 notices, generated travel Xacro and installed copies private.
The source assets live under Git-ignored `urdf/lab_twin/`. Use `--offline`
to regenerate from cached inputs. New checkouts need an import and build.

`robot_model:=auto` prefers the installed travel model. `lab_twin` requires it.
`simple` selects a 0.54 m square base with a fixed 0.75 m transverse rail.
The ground-level origin uses +X forward, +Y left and +Z up. Both arm
joint 4 angles are +90° with other arm joints at zero, folding grippers upward.
Collision boxes approximate individual parts. Wheel meshes and three passive
D405 housings supply no control or sensing. Gazebo retains approximate
contacts, provisional 80 kg base mass and inertias.

### Vertical rail joint

`lab_carriage` groups the holder, arms and grippers on `rail_carriage`.
The prismatic `linear_rail` reads zero at the exported pose, 0.75 m along
a 1 m stroke. Joint limits are −0.75 to +0.25 m. `rail_max_speed` defaults
to 0.10 m/s. The carriage contributes 21.2 kg from model link masses.
The head camera stays on the mast. `rail_travel.json` records the stroke,
exported position and moving collision boxes.

### Local arm-base span

Two local STL copies compress flange ends beyond |Y| = 0.34 m to fit
±0.38 m. Mounts, 0.61 m arm spacing and upstream meshes remain unchanged.
Collision boxes follow the modified plates. Bolt details are illustrative.
Regenerate older models before using the 76 cm footprint.

```bash
python3 src/robot_description/scripts/import_lab_twin.py --offline
colcon build --symlink-install --packages-select robot_description robot_costmap_plugins robot_navigation
source install/setup.bash
```

## Forward-facing Gemini 335L

[gemini_335l.py](scripts/gemini_335l.py) generates one COLLADA visual for
Gazebo and RViz at build time. The housing, 95 mm stereo baseline and apertures
follow the [Orbbec Gemini 330 series drawing, page 14](https://www.orbbec.com/wp-content/uploads/2025/06/Gemini-330-series-Datasheet-V1.6.pdf#page=14).
The finish, individual lens details, cooling fins and ports are illustrative.
The navigation collision box and nominal optical frames remain independent.
See the [assembled robot](../../Progress_Reports/lab_sim_to_real_2026-12-23/robot.png)
and the [Gazebo camera close-up](../../Progress_Reports/lab_sim_to_real_2026-12-23/gemini.png).

The 27 × 124 × 29 mm housing sits on a 10 mm shelf at
(0.3075, 0, 0.3205) m, flush with the carriage at X≈0.321 m.
The simple model uses a taller shelf. Both Gazebo visuals omit collisions
to prevent self-hits. Measure the bracket and optical center for hardware.

The [simulation](../robot_simulation/README.md) shares Xacro pose arguments.
`camera_x`, `camera_y` and `camera_z` use metres. `camera_roll` and
`camera_yaw` default to zero radians. `camera_pitch:=auto` tilts down only
when needed to meet `camera_ground_distance:=1.0` beyond the deck.
At deck height the level view meets ground at X≈0.811 m and can miss
overhangs. Overrides leave the bracket, rail and footprint fixed.

```bash
source /opt/ros/jazzy/setup.bash
xacro src/robot_description/urdf/flow_base.urdf.xacro \
  camera_z:=1.50 camera_pitch:=0.174533 | check_urdf /dev/stdin
```

```text
base_link
  -> rail_support_link
  -> arm_rail_link
  -> camera_link
    -> camera_imu_frame
    -> camera_depth_frame
      -> camera_depth_optical_frame
```

The depth and IMU frames share the camera mount. The optical transform
rotates coordinates for camera conventions. The URDF defines geometry
only. RGB geometry is excluded. Gazebo generates the actual samples for depth projection.

Optical axes are Z forward, X right and Y down. `camera_scan_frame` stays
level at the camera’s X/Y and yaw, Z=0.22 m. Costmaps and the collision
monitor use `/scan`. AMCL uses `/scan_localization`. Disable nominal transforms
with `camera_nominal_depth_frames:=false` when the physical driver supplies
calibrated frames. Replace simulated IMU geometry with measured gyro TF.

Gazebo sets `camera_hfov` and `camera_vfov` to 90° and 65°, requests 30 Hz
and clips depth to 0.25–6 m. Real coverage depends on profile and calibration.
See [specifications](https://store.orbbec.com/products/gemini-335l),
[datasheet](https://www.orbbec.com/wp-content/uploads/2025/06/Gemini-330-series-Datasheet-V1.6.pdf)
and [REP-103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst).
