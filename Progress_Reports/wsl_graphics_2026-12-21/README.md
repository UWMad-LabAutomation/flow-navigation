# WSL graphics checks · 2026-12-21

The default lab launch selected **D3D12 (NVIDIA GeForce GTX 1660 SUPER)**
in Gazebo. RViz opened the WSL GPU device and loaded NVIDIA's D3D12 driver.
Explicit software fallback selected llvmpipe in Gazebo even with both D3D12
overrides set in the parent shell.

## Integrated lab results

| Observation | Default (`software_gl:=auto`) | `software_gl:=1` |
|---|---|---|
| Gazebo Ogre 2 `GL_VENDOR` | Microsoft Corporation | Mesa |
| Gazebo Ogre 2 `GL_RENDERER` | D3D12 (NVIDIA GeForce GTX 1660 SUPER) | llvmpipe (LLVM 20.1.2, 256 bits) |
| RViz log | OpenGl version: 4.6 (GLSL 4.6) | OpenGl version: 4.5 (GLSL 4.5) |
| `GALLIUM_DRIVER` and `MESA_LOADER_DRIVER_OVERRIDE` in both GUIs | Both `d3d12` | Both unset |
| `LIBGL_ALWAYS_SOFTWARE` in both GUIs | Unset | `1` |
| Open `/dev/dxg` handles per GUI | 1 | 0 |
| RViz Navigation and Localization indicators | Both active | Both active |

Gazebo's renderer string came from `$HOME/.gz/rendering/ogre2.log` in each
test home. RViz did not print an adapter name. In automatic mode each GUI
loaded `libd3d12.so`, `libd3d12core.so` and `libnvwgf2umx.so`. Neither GUI
loaded these libraries in the software run. The Gazebo server inherited
the GUI's settings through `gz sim` but had no GPU handle in either run.
In automatic mode the ROS bridges, robot state publisher, EKF, planner
and controller had neither driver override.

The RViz windows showed the map, costmap and robot in both modes despite
an `indexed_8bit_image` GLSL sampler link error. The status bar read 31 fps
in the automatic capture and 5 fps in the software capture. These are
single observations at different times. No sustained frame rate or speedup
was measured.

## Reproduction

The integrated tree was based on `6a0bedb` with private scene and travel
assets installed locally. Only `software_gl` changed among the 16 lab launch
defaults, from `1` to `auto`. The spawn remained (−2.6, 0.9, −π/2), with
the hallway, Omni planning, height checking, rail control, 10 Hz CPU camera
and IMU fusion enabled. See [graphics options](../../src/robot_navigation/README.md#wsl-rendering)
for `auto`, `0` and `1`.

Run from the workspace root. The tests used ROS domain 76 after checking
it was unused. Pick a free domain and run one simulation at a time.
Each visible run used a separate temporary home and Gazebo partition.

```bash
./flow build robot_navigation
./flow test robot_simulation && ./flow test robot_navigation && ./flow test robot_cpu_camera
source install/setup.bash
export ROS_DOMAIN_ID=76
unset GZ_PARTITION LIBGL_ALWAYS_SOFTWARE GALLIUM_DRIVER MESA_LOADER_DRIVER_OVERRIDE
python3 src/robot_simulation/scripts/check_cpu_camera.py

# Automatic selection
ros2 launch robot_navigation lab_sim.py

# After the first launch exits, test software fallback with inherited overrides
env GALLIUM_DRIVER=d3d12 MESA_LOADER_DRIVER_OVERRIDE=d3d12 \
  ros2 launch robot_navigation lab_sim.py software_gl:=1
```

During each launch, check the process environments from a second terminal.

```bash
python3 src/robot_simulation/scripts/check_wsl_graphics.py
```

The first software attempt cleared the overrides but timed out waiting
for Gazebo's world list. ROS launch escalated shutdown for several processes.
The longer retry loaded the lab and produced the software results above.
Both completed runs returned 0 after SIGINT. Some child processes reported
exit −2 during shutdown. No test processes remained. No motion goals were sent.

## Build and CPU sensing

The build completed nine packages. All 142 tests passed with no skips,
including partial D3D12 overrides, native Linux selection, Gazebo environment
scoping, runtime RViz settings, all lab graphics modes and diagnostic parsing.

| Package | Passed |
|---|---:|
| `robot_simulation` | 75 |
| `robot_navigation` | 63 |
| `robot_cpu_camera` | 4 |

The two Python suites emitted flake8 warnings about forking a multithreaded
process. The independent headless camera check passed collision-only geometry,
occlusion, moving obstacles, clipping and floor checks. It measured 30.00 Hz
in simulation time, 25.05 Hz wall time and a maximum floor height error of
0.000176 m. The simulated Gemini `PointCloud2` comes from CPU physics rays.
These checks establish neither GPU rendering nor physical camera performance.

## Standalone OpenGL probe

The WSL kernel was `6.18.58.1-microsoft-standard-WSL2`. The host exposed
`/dev/dxg` and `/usr/lib/x86_64-linux-gnu/dri/d3d12_dri.so`. The
[three shell probes](../../src/robot_simulation/README.md#wsl-graphics-diagnostics)
used `qtdiag` because `glxinfo` was absent.

| Shell | Vendor | Renderer |
|---|---|---|
| Default | Mesa | llvmpipe (LLVM 20.1.2, 256 bits) |
| Explicit D3D12 | Microsoft Corporation | D3D12 (NVIDIA GeForce GTX 1660 SUPER) |
| Forced software | Mesa | llvmpipe (LLVM 20.1.2, 256 bits) |

The second terminal's default probe still reported llvmpipe during the
GPU launch. Its result applies only to that probe. Inside the restricted
sandbox the driver file was visible, `/dev/dxg` was missing and Qt could
not open display `:0`. The diagnostic reported `unknown` for vendor,
renderer and software status.
