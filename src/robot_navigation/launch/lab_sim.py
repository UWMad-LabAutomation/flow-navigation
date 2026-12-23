# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Launch the imported rolling-mill room with matching Gazebo and Nav2 coordinates."""

import json
import math
from pathlib import Path
import re
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import numpy as np
from robot_navigation.lab_heights import configure, wait_recovery
from robot_navigation.lateral_gate import zones_from_layout
from robot_navigation.launch_arguments import drive_arguments
from robot_navigation.navigation_safety import configure_motion
from robot_simulation.lab_scene import check_spawn, generate_lab, RESOLUTION
from robot_simulation.layout import load_layout, walkers
from robot_simulation.person import parse_people
import yaml

DEFAULT_PERSON = '-1.0,-10.0,1.5708'


def roll_global_costmap(params):
    """Let goals lie beyond the part of the map seen so far."""
    params['global_costmap']['global_costmap']['ros__parameters'].update(
        {'rolling_window': True, 'width': 20, 'height': 20})


def _views(nav, output, flat, hallway, grid=None, origin=None, depth_image=False):
    """Use lab-scale views without editing the user's Gazebo or maze RViz preferences."""
    config = yaml.safe_load((nav / 'config/flow_navigation.rviz').read_text())
    if depth_image:
        config['Visualization Manager']['Displays'].append({
            'Class': 'rviz_default_plugins/Image', 'Name': 'Gemini Depth', 'Enabled': True,
            'Topic': {'Value': '/camera/depth/image_raw', 'Depth': 1,
                      'Reliability Policy': 'Reliable', 'Durability Policy': 'Volatile'},
            'Normalize Range': False, 'Min Value': .25, 'Max Value': 6.,
        })
    view = config['Visualization Manager']['Views']['Current']
    if flat:
        # A camera map's frame is the starting pose, so keep "ahead at start" up.
        view.update({'Scale': 70, 'Angle': -math.pi / 2, 'X': 0.0, 'Y': 0.0})
    elif origin is not None:
        # The user's preferred plan view of the generated lab (RViz scale is pixels per metre).
        view.update({'Scale': 42.0, 'Angle': math.pi, 'X': -6.45, 'Y': -4.475})
    elif hallway:
        view.update({'Scale': 60, 'Angle': 0.0, 'X': -1.0, 'Y': -3.5})
    else:
        view.update({'Scale': 135, 'Angle': 0.0, 'X': -0.88, 'Y': -0.025})
    (output / 'lab.rviz').write_text(yaml.safe_dump(config, sort_keys=False))

    prefix = Path(get_package_prefix('gz_sim_vendor'))
    template = prefix / 'opt/gz_sim_vendor/share/gz/gz-sim8/gui/gui.config'
    if not template.is_file():
        return ''
    pose, yaw = '-0.88 -0.50 8.7', math.pi / 2
    if origin is not None:
        size = np.array(grid.shape[::-1]) * RESOLUTION
        centre = origin + size / 2
        pose = f'{centre[0]:.2f} {centre[1]:.2f} {max(8.7, 0.9 * size.max()):.1f}'
        yaw = math.pi  # plan north (the sketch's up) is world -x
    gui = re.sub(r'<camera_pose>.*?</camera_pose>',
                 f'<camera_pose>{pose} 0 1.515 {yaw:.8f}</camera_pose>',
                 template.read_text(), count=1)
    (output / 'gui.config').write_text(gui)
    return str(output / 'gui.config')


def _launch_lab(context):
    """Resolve overrides once for both the physical spawn and AMCL."""
    nav = Path(get_package_share_directory('robot_navigation'))
    worlds = Path(get_package_share_directory('robot_simulation')) / 'worlds'
    travel = Path(get_package_share_directory('robot_description')) / 'urdf/lab_twin/travel.xacro'
    model = LaunchConfiguration('robot_model').perform(context)
    if model == 'lab_twin' and not travel.is_file():
        raise FileNotFoundError(
            'The detailed lab robot requires python3 src/robot_description/scripts/'
            'import_lab_twin.py and a rebuild of robot_description. For flat navigation '
            'with the simplified robot, use robot_model:=simple.')
    output = Path(tempfile.mkdtemp(prefix='flow_lab_'))
    spawn = tuple(float(LaunchConfiguration(key).perform(context))
                  for key in ('spawn_x', 'spawn_y', 'spawn_yaw'))
    if not all(map(math.isfinite, spawn)):
        raise ValueError('Lab spawn must have finite X, Y and yaw')
    roof = LaunchConfiguration('ceiling').perform(context) == 'true'
    ceiling = roof and LaunchConfiguration('show_ceiling').perform(context) == 'true'
    full = LaunchConfiguration('full_collisions').perform(context) == 'true'
    slam = LaunchConfiguration('slam').perform(context) == 'true'
    external = LaunchConfiguration('localization').perform(context) == 'external'
    if external and slam:
        raise ValueError('slam:=true cannot be combined with localization:=external')
    hallway = LaunchConfiguration('hallway').perform(context) == 'true'
    layout = LaunchConfiguration('layout').perform(context).strip()
    if not hallway or layout == 'none':
        layout = ''
    saved = LaunchConfiguration('map').perform(context)
    if saved:
        saved = str(Path(saved).expanduser().resolve())
        if slam or not Path(saved).is_file():
            raise ValueError(f'map:= needs an existing map YAML and slam:=false, got {saved}')
    # A camera-built map is flat and its frame is the mapping run's starting pose.
    flat = slam or bool(saved)
    shadows = LaunchConfiguration('shadows').perform(context) == 'true'
    furnish = LaunchConfiguration('furnishings').perform(context) == 'true'
    text = LaunchConfiguration('people').perform(context).strip()
    walking = []
    if text == 'none':
        text = ''
    elif text == 'auto':
        if layout:
            # Two-point routes turn in place and retrace the same lane.
            text, walking = '', walkers(load_layout(worlds, layout))
        else:
            # Out of the way past the hallway's open end, facing back toward it.
            text = DEFAULT_PERSON if hallway else ''
    # Camera maps know only the flat grid: no lab heights, rail or docks.
    layers = LaunchConfiguration('layers').perform(context) == 'true'
    layered = (layers and not flat and travel.is_file() and model != 'simple'
               and LaunchConfiguration('planner').perform(context) == 'omni')
    # Only crop the localization map when independent full-body checks still
    # guard the low and overhead geometry missing from the teammate's slice.
    grid, origin = generate_lab(worlds, output, spawn, ceiling, full, hallway, shadows,
                                parse_people(text), layout or None, walking, furnish, roof,
                                map_band=(.10, 1.80) if layered and full else None)
    params = yaml.safe_load((nav / 'config/nav2_flow_params.yaml').read_text())
    configure_motion(params, live_grid=slam)
    cm = params['global_costmap']['global_costmap']['ros__parameters']
    rail = None
    if layered:
        zones = None
        if layout:
            mill = [float(v) for v in (output / 'person_keepout.txt').read_text().split()]
            zones = zones_from_layout(load_layout(worlds, layout), mill)
        rail = configure(params, travel, output, origin, spawn, zones)
    else:
        check_spawn(grid, origin, spawn, json.loads(cm['footprint']), cm['footprint_padding'])
    if slam:
        # Exploration can expand beyond the initial camera view.
        roll_global_costmap(params)
    if not layered:
        (output / 'mapping_params.yaml').write_text(yaml.safe_dump(params))
    image = LaunchConfiguration('depth_image').perform(context) == 'true'
    window = LaunchConfiguration('depth_window').perform(context)
    show_depth = image and (window == 'true' or (
        window == 'auto' and LaunchConfiguration('gui').perform(context) == 'true'))
    # Avoid displaying and converting the full image twice by default.
    gui = _views(nav, output, flat, hallway, grid, origin if layout else None,
                 image and not show_depth)
    args = {name: LaunchConfiguration(name) for name in (
        'planner', 'slam', 'camera_far', 'camera_batch', 'depth_image', 'use_imu', 'gui',
        'use_rviz', 'robot_model', 'clock_rate', 'drive', 'localization', 'swerve_profile')}
    cuda = Path(get_package_prefix('robot_gpu_camera')) / 'lib/libflow_camera_cuda.so'
    gpu = (LaunchConfiguration('camera_backend').perform(context) == 'auto'
           and args['camera_batch'].perform(context) == 'true' and cuda.is_file())
    for key, fast, fallback in [('camera_fps', '30', '10'), ('camera_ray_width', '160', '80'),
                                ('camera_ray_height', '90', '45')]:
        requested = LaunchConfiguration(key).perform(context)
        args[key] = (fast if gpu else fallback) if requested == 'auto' else requested
    args.update({
        'map': str(output / 'lab.yaml'), 'world': str(output / 'lab.sdf'),
        'rviz_config': str(output / 'lab.rviz'), 'gz_gui_config': gui,
        'set_initial_pose': 'false' if external else 'true',
        'initial_x': str(spawn[0]), 'initial_y': str(spawn[1]),
        'initial_yaw': str(spawn[2]),
    })
    if saved:
        # Start where the mapping run started: the origin of the saved map.
        args.update({'map': saved, 'allow_unknown': 'false',
                     'initial_x': '0.0', 'initial_y': '0.0', 'initial_yaw': '0.0'})
    if layered:
        args['params_file'] = str(output / 'height_params.yaml')
        args['controller_overrides'] = str(nav / 'config/nav2_lab_omni.yaml')
    else:
        args['params_file'] = str(output / 'mapping_params.yaml')
    # No blind backup: the camera cannot see behind the robot.
    trees = nav / 'behavior_trees'
    args['nav_to_pose_bt'] = wait_recovery(trees / 'navigate_holonomic.xml', output)
    args['nav_through_poses_bt'] = wait_recovery(
        trees / 'navigate_through_poses_holonomic.xml', output)
    actions = []
    if rail is not None:
        args.update(swerve_rail='true', rail_stroke=str(rail['stroke']),
                    rail_offset=str(rail['position_at_zero']))
        docks = str(nav / 'config/lab_docks.yaml')
        common = {'use_sim_time': True, 'height_file': rail['height_file'],
                  'position_at_zero': rail['position_at_zero'],
                  'height_offset': rail['height_offset']}
        # Rail motion needs clearance data, so these run only with height-aware checks.
        actions = [
            Node(package='robot_navigation', executable='rail_controller',
                 name='rail_controller', output='screen', parameters=[{
                     **common, 'stroke': rail['stroke'],
                     'monitor_sources': rail['monitor_sources'],
                     'monitor_min_heights': rail['monitor_min_heights'],
                     'monitor_max_heights': rail['monitor_max_heights']}]),
            Node(package='robot_navigation', executable='mode_manager',
                 name='mode_manager', output='screen',
                 parameters=[{**common, 'docks_file': docks, 'external': external}]),
            Node(package='robot_navigation', executable='dock_manager',
                 name='dock_manager', output='screen',
                 parameters=[{**common, 'docks_file': docks, 'stroke': rail['stroke'],
                              'transit_height_m': rail['beam_top_at_zero']}]),
        ]
    if show_depth:
        actions.append(Node(package='robot_navigation', executable='depth_view', output='screen',
                            parameters=[{'far': float(args['camera_far'].perform(context))}]))
    return actions + [
        SetEnvironmentVariable('FLOW_CAMERA_BACKEND', LaunchConfiguration('camera_backend')),
        LogInfo(msg=f'Lab height-aware collision checking = {layered}; '
                    f'rail control = {rail is not None}'),
        LogInfo(msg=f'Rolling mill lab | spawn (x, y, yaw) = {spawn} | files in {output}'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav / 'launch/navigation_launch.py')),
            launch_arguments=args.items()),
    ]


def _configure_lab_graphics(context):
    """Apply explicit software_gl choices without overwriting shell defaults in auto mode."""
    software_gl = LaunchConfiguration('software_gl').perform(context).strip().lower()
    if software_gl == 'auto':
        return []
    if software_gl == '1':
        for key in ('GALLIUM_DRIVER', 'MESA_LOADER_DRIVER_OVERRIDE'):
            if context.environment.get(key, '').strip() == 'd3d12':
                context.environment.pop(key, None)
        return [SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1')]
    return [SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '0')]


def generate_launch_description():
    """Set interactive defaults only for the lab launch."""
    return LaunchDescription(drive_arguments(default_drive='swerve') + [
        DeclareLaunchArgument(
            'software_gl', default_value='auto', choices=['auto', '0', '1'],
            description='Graphics mode: auto uses GPU D3D12 on WSL unless overridden, '
                        '1 forces software GL, 0 clears LIBGL_ALWAYS_SOFTWARE.',
        ),
        DeclareLaunchArgument(
            'planner', default_value='omni', choices=['omni', 'hybrid'],
            description='Omni supports sideways travel. Hybrid A* uses a flat footprint.'),
        DeclareLaunchArgument(
            'clock_rate', default_value='50',
            description='Relay /clock at this many simulated Hz (0 = every Gazebo step). '
                        'Physics and swerve still step at 200 Hz.'),
        DeclareLaunchArgument('camera_fps', default_value='auto',
                              description='Simulated Hz. Auto uses 30 with CUDA, 10 on CPU.'),
        DeclareLaunchArgument('camera_ray_width', default_value='auto',
                              description='Navigation cloud columns. Auto uses 160 or 80 on CPU.'),
        DeclareLaunchArgument('camera_ray_height', default_value='auto',
                              description='Navigation cloud rows. Auto uses 90 or 45 on CPU.'),
        DeclareLaunchArgument(
            'camera_far', default_value='6.0',
            description='Simulated optical depth limit in metres. Defaults to the ideal range.'),
        DeclareLaunchArgument(
            'camera_batch', default_value='true', choices=['true', 'false'],
            description='Use a synchronized collision snapshot. False uses native Gazebo rays.'),
        DeclareLaunchArgument(
            'camera_backend', default_value='auto', choices=['auto', 'cpu'],
            description='Auto tries CUDA for batched rays and retries on Bullet if unavailable.'),
        DeclareLaunchArgument(
            'depth_image', default_value='true', choices=['true', 'false'],
            description='Publish optical depth and CameraInfo. Also enables depth displays.'),
        DeclareLaunchArgument(
            'depth_window', default_value='auto', choices=['auto', 'true', 'false'],
            description='Open a Gemini depth window with Gazebo. False uses RViz instead.'),
        DeclareLaunchArgument(
            'slam', default_value='false', choices=['true', 'false'],
            description='Start with an empty map and build a flat 2D grid from the camera.'),
        DeclareLaunchArgument(
            'map', default_value='',
            description='Saved camera map to navigate on. Use the spawn it was mapped from.'),
        DeclareLaunchArgument(
            'hallway', default_value='true', choices=['true', 'false'],
            description='Open the lab door. false closes the lab and disables the layout.'),
        DeclareLaunchArgument(
            'layers', default_value='true', choices=['true', 'false'],
            description='Enable three height bands, rail control and docks with Omni, '
                        'the generated map and the detailed robot.'),
        DeclareLaunchArgument('use_imu', default_value='true',
                              description='Fuse gyro data with wheel odometry.'),
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window.'),
        DeclareLaunchArgument('use_rviz', default_value='true', description='Open RViz.'),
        DeclareLaunchArgument(
            'robot_model', default_value='lab_twin', choices=['auto', 'lab_twin', 'simple'],
            description='Require the folded travel model. Auto allows a simple fallback.'),
        DeclareLaunchArgument('spawn_x', default_value='-2.6', description='Map X in metres.'),
        DeclareLaunchArgument('spawn_y', default_value='0.9', description='Map Y in metres.'),
        DeclareLaunchArgument('spawn_yaw', default_value=str(-math.pi / 2),
                              description='Map yaw in radians.'),
        DeclareLaunchArgument(
            'ceiling', default_value='true', choices=['true', 'false'],
            description='Enable ceilings and light panels over the middle rooms.'),
        DeclareLaunchArgument(
            'show_ceiling', default_value='false', choices=['true', 'false'],
            description='With ceiling:=true, extend the roof over the entire lab and hallways.'),
        DeclareLaunchArgument(
            'layout', default_value='mse_lab_approx',
            description='Walls and floors around the lab from layouts/<name>.yaml. '
                        'Use none for the older fixed hallway.'),
        DeclareLaunchArgument('furnishings', default_value='true', choices=['true', 'false'],
                              description='Add visual-only furniture to the sealed layout rooms.'),
        DeclareLaunchArgument('shadows', default_value='true', choices=['true', 'false'],
                              description='Cast shadows. Turn off to gain GUI frame rate.'),
        DeclareLaunchArgument(
            'people', default_value='auto',
            description="Auto uses the layout's walker or a standing person past the original "
                        "hallway. Use none to disable people or 'x,y,yaw;x,y,yaw' for standing "
                        'people outside the mill room.'),
        DeclareLaunchArgument(
            'full_collisions', default_value='true', choices=['true', 'false'],
            description='Keep separate collision shapes for small fittings.'),
        OpaqueFunction(function=_configure_lab_graphics),
        OpaqueFunction(function=_launch_lab),
    ])
