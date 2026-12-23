#!/usr/bin/env python3
"""Launch the FLOW base Gazebo simulation and ROS bridges."""

import math
import os
from pathlib import Path
import shlex
import uuid
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable, DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
    LogInfo, OpaqueFunction, SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from robot_simulation.graphics_configuration import graphics_environment, is_software_gl
from robot_simulation.sensor_configuration import (
    CAMERA_POSE_ARGUMENTS, configure_sensor_world, IMU_TOPIC,
    POINTS_TOPIC, RAIL_COMMAND_TOPIC, sensor_launch_arguments, SWERVE_TOPIC,
)
import xacro


def _launch_simulation(context):
    """Configure the depth camera before starting Gazebo and its matching bridges."""
    description_share = get_package_share_directory('robot_description')
    ros_gz_share = get_package_share_directory('ros_gz_sim')
    use_imu_text = LaunchConfiguration('use_imu').perform(context).lower()
    if use_imu_text not in ('true', 'false'):
        raise ValueError('use_imu must be true or false')
    use_imu = use_imu_text == 'true'
    swerve = LaunchConfiguration('drive').perform(context) == 'swerve'
    depth_image = LaunchConfiguration('depth_image').perform(context) == 'true'
    estimation = LaunchConfiguration('start_estimation').perform(context) == 'true'
    world_file = LaunchConfiguration('world').perform(context)
    pose = {name: LaunchConfiguration(name).perform(context)
            for name in CAMERA_POSE_ARGUMENTS}
    if float(pose['camera_ground_distance']) <= 0:
        raise ValueError('camera_ground_distance must be positive')
    description_file = os.path.join(
        description_share, 'urdf', 'flow_base.urdf.xacro')
    robot_description = xacro.process_file(
        description_file, mappings=pose).toxml()
    configured_world = configure_sensor_world(
        world_file, robot_description,
        horizontal_fov=float(LaunchConfiguration('camera_hfov').perform(context)),
        vertical_fov=float(LaunchConfiguration('camera_vfov').perform(context)),
        near=float(LaunchConfiguration('camera_near').perform(context)),
        far=float(LaunchConfiguration('camera_far').perform(context)),
        fps=float(LaunchConfiguration('camera_fps').perform(context)),
        ray_width=int(LaunchConfiguration('camera_ray_width').perform(context)),
        ray_height=int(LaunchConfiguration('camera_ray_height').perform(context)),
        imu_enabled=use_imu, swerve=swerve, depth_image=depth_image,
        batch_rays=LaunchConfiguration('camera_batch').perform(context) == 'true',
    )
    gui = LaunchConfiguration('gui').perform(context).lower()
    if gui not in ('true', 'false'):
        raise ValueError('gui must be true or false')
    gz_args = '-r ' if gui == 'true' else '-r -s '
    gui_config = LaunchConfiguration('gz_gui_config').perform(context)
    if gui == 'true' and gui_config:
        gz_args += '--gui-config ' + shlex.quote(gui_config) + ' '
    # Bind time to this world, even when another Gazebo process owns /clock.
    world_name = ET.parse(configured_world).find('world').get('name')
    world_clock = f'/world/{world_name}/clock'

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': gz_args + shlex.quote(str(configured_world)),
            'on_exit_shutdown': 'true',
        }.items(),
    )

    clock_rate = float(LaunchConfiguration('clock_rate').perform(context))
    if not (clock_rate == 0 or 10 <= clock_rate <= 1000):
        raise ValueError('clock_rate must be 0 (every step) or between 10 and 1000 Hz')
    # With a relay the bridge feeds it, and it publishes the /clock that nodes use.
    clock_topic = '/clock_raw' if clock_rate else '/clock'
    bridge_arguments = [world_clock + '@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    remappings = [(world_clock, clock_topic)]
    if swerve:
        bridge_arguments.append(SWERVE_TOPIC + '@geometry_msgs/msg/Twist]gz.msgs.Twist')
        remappings.append((SWERVE_TOPIC, '/swerve/achieved'))
    else:
        bridge_arguments.extend([
            '/model/flow_base/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
            '/model/flow_base/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        ])
        remappings.extend([
            ('/model/flow_base/cmd_vel', '/cmd_vel'),
            ('/model/flow_base/odometry', '/wheel/odometry/raw' if use_imu else '/odom'),
        ])
    if ET.parse(configured_world).find(".//joint[@name='linear_rail']") is not None:
        # Joint coordinates: 0 is the exported travel pose. The rail controller
        # converts between these and the driver's 0-to-stroke metres.
        state_topic = f'/world/{world_name}/model/flow_base/joint_state'
        bridge_arguments.extend([
            state_topic + '@sensor_msgs/msg/JointState[gz.msgs.Model',
            RAIL_COMMAND_TOPIC + '@std_msgs/msg/Float64]gz.msgs.Double',
        ])
        remappings.extend([(state_topic, '/joint_states'),
                           (RAIL_COMMAND_TOPIC, '/swerve/joint_position' if swerve
                            else '/rail/joint_command')])
    if not use_imu and not swerve:
        bridge_arguments.append('/model/flow_base/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V')
        remappings.append(('/model/flow_base/tf', '/tf'))
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=bridge_arguments,
        remappings=remappings,
        output='screen',
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
        output='screen',
    )

    actions = [
        # Keep leftover Gazebo worlds from sharing camera and command topics.
        # Respect an explicit partition so external Gazebo tools can join it.
        SetEnvironmentVariable('GZ_PARTITION', os.environ.get(
            'GZ_PARTITION') or f'flow_{uuid.uuid4().hex}'),
        LogInfo(msg=f'FLOW generated world={configured_world}'),
        gz_sim, bridge, robot_state_publisher,
    ]
    if clock_rate:
        actions.append(Node(
            package='robot_clock_relay', executable='clock_relay', name='clock_relay',
            parameters=[{'rate': clock_rate}], output='screen'))
    graphics = graphics_environment(context.environment)
    if gui == 'true':
        effective_env = {**context.environment, **graphics}
        if graphics:
            actions[2] = GroupAction(
                scoped=True,
                actions=[
                    *(SetEnvironmentVariable(name, value) for name, value in graphics.items()),
                    LogInfo(msg=(
                        'FLOW WSLg Gazebo GUI graphics: requesting Mesa D3D12 ('
                        + ', '.join(f'{k}={v}' for k, v in sorted(graphics.items())) + ')')),
                    gz_sim,
                ],
            )
        elif is_software_gl(effective_env):
            actions.insert(2, LogInfo(
                msg='FLOW Gazebo GUI graphics: software OpenGL override active'))
    if use_imu:
        actions.extend([
            Node(
                package='ros_gz_bridge', executable='parameter_bridge', name='imu_bridge',
                arguments=[IMU_TOPIC + '@sensor_msgs/msg/Imu[gz.msgs.IMU'],
                remappings=[(IMU_TOPIC, '/camera/imu/raw')],
                parameters=[{'override_frame_id': 'camera_imu_frame'}], output='screen'),
        ])
    if estimation and (use_imu or swerve):
        actions.extend([
            Node(
                package='robot_simulation', executable='inertial_measurements',
                parameters=[{'use_sim_time': True}], output='screen'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    get_package_share_directory('robot_state_estimation'),
                    'launch', 'state_estimation.launch.py')),
                launch_arguments={'use_sim_time': 'true'}.items()),
        ])
    plugin_lib = Path(get_package_prefix('robot_gpu_camera')) / 'lib'
    if not (plugin_lib / 'libflow_gpu_camera.so').is_file():
        raise RuntimeError('Build robot_gpu_camera with colcon before camera launch')
    actions.insert(0, AppendEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', str(plugin_lib)))
    if depth_image:
        # Keep image serialization and reliable display traffic off the clock/drive bridge.
        actions.append(Node(
            package='ros_gz_bridge', executable='parameter_bridge', name='depth_image_bridge',
            arguments=['/camera/depth/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                       '/camera/depth/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'],
            output='screen'))
    # Harmonic's depth-camera cloud contains X-forward/Y-left/Z-up points,
    # even when optical_frame_id labels its messages. Correct only the
    # cloud header; the images and CameraInfo correctly use optical axes.
    actions.append(Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='depth_points_bridge',
        parameters=[{
            'override_frame_id': 'camera_depth_frame',
            'bridge_names': ['depth_points'],
            'bridges.depth_points.ros_topic_name': '/camera/depth/points',
            'bridges.depth_points.gz_topic_name': POINTS_TOPIC,
            'bridges.depth_points.ros_type_name': 'sensor_msgs/msg/PointCloud2',
            'bridges.depth_points.gz_type_name': 'gz.msgs.PointCloudPacked',
            'bridges.depth_points.direction': 'GZ_TO_ROS',
            # Prefer fresh clouds over delivery of queued old frames.
            'bridges.depth_points.qos_profile': 'SENSOR_DATA',
            'bridges.depth_points.publisher_queue': 1,
        }],
        output='screen',
    ))
    half_fov = math.radians(float(pose['camera_hfov'])) / 2.0
    actions.append(Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='camera_to_scan',
        remappings=[('cloud_in', '/camera/depth/points'), ('scan', '/scan')],
        parameters=[{
            'use_sim_time': True,
            'target_frame': 'camera_scan_frame',
            'transform_tolerance': 0.1,
            'queue_size': 1,
            # Heights are relative to the level scan frame at Z=0.22 m.
            'min_height': -0.12,
            'max_height': 1.53,
            'angle_min': -half_fov,
            # Small padding keeps a point exactly on the last bin edge
            # inside the converter's allocated ranges array.
            'angle_max': half_fov + 1.0e-5,
            'angle_increment': math.radians(0.5),
            'scan_time': 1.0 / float(LaunchConfiguration('camera_fps').perform(context)),
            'range_min': float(LaunchConfiguration('camera_near').perform(context)),
            'range_max': float(LaunchConfiguration('camera_far').perform(context)),
            # No depth return is unknown, not evidence of clear space.
            'use_inf': False,
            'inf_epsilon': 1.0,
        }],
        output='screen',
    ))
    # Preserve lookup of assets next to the input world after making a copy.
    actions.insert(0, AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', str(Path(world_file).resolve().parent)))
    return actions


def generate_launch_description():
    """Declare FLOW simulation options."""
    simulation_share = get_package_share_directory('robot_simulation')
    return LaunchDescription(sensor_launch_arguments() + [
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(simulation_share, 'worlds', 'flow_base.sdf'),
            description='SDF world file to load in Gazebo.',
        ),
        DeclareLaunchArgument('gz_gui_config', default_value=''),
        DeclareLaunchArgument('drive', default_value='mecanum', choices=['mecanum', 'swerve']),
        DeclareLaunchArgument('start_estimation', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=_launch_simulation),
    ])
