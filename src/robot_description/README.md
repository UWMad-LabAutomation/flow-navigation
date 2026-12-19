# robot_description

## Local LinearBot model

From the workspace root, with GitHub CLI authenticated for read access to
`UWMad-LabAutomation/lab-twin` and Python NumPy and SciPy available, run

```bash
source /opt/ros/jazzy/setup.bash
python3 src/robot_description/scripts/import_lab_twin.py
colcon build --symlink-install --packages-select robot_description
source install/setup.bash
```

The importer reads a pinned Git tree, verifies each blob and keeps the
assembled URDF, 22 meshes, D405 notices and generated travel Xacro under
`urdf/lab_twin/`. These private files are Git-ignored. Keep them local,
including the installed package. Use `--offline` to regenerate from the
previously fetched inputs. A new checkout needs its own import and build.

The default `robot_model:=auto` selects the installed travel Xacro when
available. Choose `robot_model:=lab_twin` to require it or
`robot_model:=simple` for the original 0.54 m square box model and fixed
0.75 m transverse rail.

The importer resolves the URDF from its centered, ground-level root, with
+X forward, +Y left and +Z up. It fixes the lift at 0.75 m extension,
both joint 4 angles at +90° and other joints at zero. This folds the
grippers upward. It combines the visuals into `base_link` and uses
axis-aligned collision boxes per part except for the wheel modules.
Gazebo retains the existing approximate wheel contacts, drive, provisional
80 kg total mass and inertias. Wheel meshes stay fixed. The three D405
housings are passive geometry. No arm, gripper or lift control is included.

### Vertical rail joint

The lab-twin parts carried by the rail (holder, both arms and grippers) are
grouped in the `lab_carriage` macro and attached to `rail_carriage` through the
prismatic `linear_rail` joint. Joint position 0 is the exported pose, 0.75 m up
the 1.0 m stroke in the travel model, so the limits are -0.75 to +0.25 m. The
joint's velocity limit is the `rail_max_speed` xacro argument, default 0.10 m/s.
The carriage mass and inertia (21.2 kg) are summed from the lab-twin link
masses. The head camera is mounted on the fixed mast in the lab-twin URDF and
does not move. `python3 src/robot_description/scripts/import_lab_twin.py --offline`
also writes `rail_travel.json` and `rail_manipulation.json` (stroke, exported
position, lift-carried collision boxes). Poses and meshes are unchanged.

### Local arm-base span

The generated travel model uses two private STL copies with the outboard
plate ends shortened to Y = ±0.38 m. The importer compresses the flange
geometry beyond |Y| = 0.34 m, keeping the housing and inboard plate edges
fixed. The rail, mounts, arm transforms and 0.61 m arm spacing are unchanged.
The pinned URDF and original meshes remain untouched. Collision boxes follow
the modified visuals. The exact plate details and bolt pattern are illustrative.

Regenerate older local models before using the 76 cm Nav2 footprint.

```bash
python3 src/robot_description/scripts/import_lab_twin.py --offline
colcon build --symlink-install --packages-select robot_description robot_costmap_plugins robot_navigation
source install/setup.bash
```

## Forward-facing Gemini 335L

The provisional 27 × 124 × 29 mm housing sits on a 10 mm shelf above the
mesh deck at Z=0.296 m. The carriage extends about 48 mm past the base, so
the shelf projects forward. The housing center is (0.3075, 0, 0.3205) m
and its front is flush with the carriage at X≈0.321 m. The simple model
uses a taller shelf to reach the same pose. Gazebo renders the shelf and
housing without collisions to avoid self-hits. Both are inside the footprint.
Measure the optical center and bracket transform before hardware use.

Auto pitch only tilts down. At this low height the level camera already sees
the ground at X≈0.811 m (about 0.54 m beyond the deck). The 1 m nominal
ground-distance target applies when the camera is high enough. A low mount
can miss nearby overhangs. The scan height filter cannot recover unseen
objects. Pose overrides leave the bracket, rail and Nav2 footprint fixed.

Adjust the pose with these Xacro arguments:

| Argument | Default | Meaning |
| --- | --- | --- |
| `camera_x` | `0.3075` | Provisional reference X in metres |
| `camera_y` | `0.0` | Leftward offset in metres |
| `camera_z` | `0.3205` | Camera reference height above the floor in metres |
| `camera_roll` | `0.0` | Roll in radians |
| `camera_pitch` | `auto` | Calculate ground coverage, or specify downward pitch in radians |
| `camera_yaw` | `0.0` | Yaw in radians; zero faces robot +X |
| `camera_hfov` | `90.0` | Simulated horizontal FOV in degrees |
| `camera_vfov` | `65.0` | Simulated vertical FOV in degrees, used to calculate ground coverage |
| `camera_image_width` | `1280` | Depth image width in pixels |
| `camera_image_height` | `800` | Depth image height in pixels |
| `camera_ground_distance` | `1.0` | Desired ground distance beyond the front edge, in metres |
| `camera_nominal_depth_frames` | `true` | Include nominal depth and optical transforms for description-only use |

For example, to inspect a different height and downward tilt:

```bash
source /opt/ros/jazzy/setup.bash
xacro src/robot_description/urdf/flow_base.urdf.xacro \
  camera_z:=1.50 camera_pitch:=0.174533 | check_urdf /dev/stdin
```

The simulation, navigation, and maze launch files expose the same pose
arguments and apply them to both URDF transforms and Gazebo sensing. Select
the simulated depth camera with `sensor:=camera`; see
[the simulation README](../robot_simulation/README.md).

The description provides this camera frame chain:

```text
base_link
  -> rail_support_link
  -> arm_rail_link
  -> camera_link
    -> camera_imu_frame
    -> camera_depth_frame
      -> camera_depth_optical_frame
```

The optical frame uses Z forward, X right, and Y down. With the default mount,
its +Z axis points forward and downward. A separate `camera_scan_frame` is
fixed to `base_link` at the camera's X/Y position and Z = 0.22 m, with zero
roll/pitch and the camera's yaw. It provides a level plane for `/scan` after
transforming the 3D points and filtering out the floor.
Before integrating the hardware driver,
set `camera_nominal_depth_frames:=false` if the driver supplies these internal
transforms, and match its frame names to this mount. The nominal simulation
IMU shares the camera mount; the physical driver's calibrated gyro transform
must replace it. RGB geometry is not included.

The configured depth FOV uses the Gemini 335L nominal specifications:
**90 degrees horizontal by 65 degrees vertical** (+/-45 degrees horizontally). View angles
originate at the camera, not at the edges of the robot. Actual coverage also
depends on mounting height, tilt, and the active camera profile/calibration.
URDF frames and geometry do not configure a sensor's field of view or
generate depth data. The Gazebo launch handles this separately and exposes
`camera_hfov` and `camera_vfov` in degrees. Independent lens focal lengths
preserve both FOVs when image resolution or aspect ratio changes.

Simulation uses 1280 x 800 at a requested 30 Hz and 0.25-6 m clipping, chosen
from Orbbec's ideal range. The advertised working range is 0.17-20 m+; minimum
depth depends on profile and disparity settings. Hardware intrinsics and
usable stereo coverage vary with calibration and distance.

The legacy `laser_link` remains for explicit `sensor:=lidar` use. The default
`sensor:=camera` activates only depth sensing in Gazebo and projects its
point cloud into `/scan` for costmaps and the collision monitor. AMCL uses
the map-filtered `/scan_localization`.

References:

- [Orbbec Gemini 335L specifications](https://store.orbbec.com/products/gemini-335l)
- [Gemini 330 series datasheet v1.6](https://www.orbbec.com/wp-content/uploads/2025/06/Gemini-330-series-Datasheet-V1.6.pdf)
- [ROS coordinate conventions (REP-103)](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst)
