# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Consume vslam_record sensor, pose and map topics without spawning Gazebo or a drive."""

from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetLaunchConfiguration, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robot_navigation.lab_heights import wait_recovery
from robot_navigation.navigation_core import navigation_core
from robot_navigation.navigation_safety import configure_motion
import yaml


def _launch(context):
    def get(name):
        return LaunchConfiguration(name).perform(context)

    nav = Path(get_package_share_directory('robot_navigation'))
    out = Path(tempfile.mkdtemp(prefix='flow_isaac_'))
    saved, grid_topic = get('map'), get('grid_topic')
    if saved and (grid_topic or not Path(saved).is_file()):
        raise ValueError('map:= needs an existing YAML and cannot be combined with grid_topic:=')
    if get('localization') == 'external' and not saved:
        raise ValueError('External map localization needs map:=. Live slices already use odom.')
    params = yaml.safe_load((nav / 'config/nav2_flow_params.yaml').read_text())
    configure_motion(params, live_grid=not saved)
    params['amcl']['ros__parameters']['base_frame_id'] = 'base_link'
    params['collision_monitor']['ros__parameters']['base_frame_id'] = 'base_link'
    params['planar_velocity_limiter']['ros__parameters']['require_isaac_inputs'] = True
    # The script's slice already lives in odom. Do not invent map -> odom.
    if not saved:
        params['global_costmap']['global_costmap']['ros__parameters']['global_frame'] = 'odom'
        params['bt_navigator']['ros__parameters']['global_frame'] = 'odom'
        params['behavior_server']['ros__parameters']['global_frame'] = 'odom'
    path = out / 'flat.yaml'
    path.write_text(yaml.safe_dump(params))
    clock = {'use_sim_time': get('use_sim_time') == 'true'}
    # Use pose once. The script owns odom -> base_link unless its broadcaster
    # was explicitly disabled. Wheel and gyro streams are optional and independent.
    ekf = {
        'frequency': 50., 'two_d_mode': True, 'sensor_timeout': .2,
        'base_link_frame': 'base_link', 'world_frame': 'odom', 'odom_frame': 'odom',
        'publish_tf': get('tf_owner') == 'ekf', 'reset_on_time_jump': True,
        'odom0': get('visual_odom_topic'), 'odom0_queue_size': 5,
        'odom0_config': [True, True, False, False, False, True] + [False]*9,
    }
    if get('wheel_odom_topic'):
        ekf.update(odom1=get('wheel_odom_topic'),
                   odom1_config=[False]*6 + [True, True, False, False, False, True] + [False]*3)
    if get('imu_topic'):
        ekf.update(imu0=get('imu_topic'), imu0_config=[False]*9 + [True]*3 + [False]*3)
    inputs = [
        Node(package='robot_navigation', executable='isaac_inputs', output='screen',
             parameters=[clock, {'live_grid': not saved, 'grid_topic': grid_topic}],
             remappings=[('/camera/depth/image_raw', get('depth_topic')),
                         ('/camera/depth/camera_info', get('camera_info_topic')),
                         ('/nvblox_node/static_map_slice', get('slice_topic')),
                         ('/visual_slam/tracking/odometry', get('visual_odom_topic'))],
             on_exit=Shutdown(reason='Isaac inputs stopped')),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             parameters=[clock, ekf], remappings=[('odometry/filtered', '/odom')],
             output='screen', on_exit=Shutdown(reason='EKF stopped')),
    ]
    settings = [SetLaunchConfiguration('params_file', str(path)),
                SetLaunchConfiguration('allow_unknown', 'false'),
                SetLaunchConfiguration('slam', 'false')]
    for key, filename in [('nav_to_pose_bt', 'navigate_holonomic.xml'),
                          ('nav_through_poses_bt', 'navigate_through_poses_holonomic.xml')]:
        settings.append(SetLaunchConfiguration(
            key, wait_recovery(nav / 'behavior_trees' / filename, out)))
    return settings + navigation_core(inputs=inputs, live_grid=not saved)


def generate_launch_description():
    """Use a live odom-frame distance slice, a trinary grid or a saved map."""
    arg = DeclareLaunchArgument
    return LaunchDescription([
        arg('use_sim_time', default_value='false', choices=['true', 'false']),
        arg('tf_owner', default_value='isaac', choices=['isaac', 'ekf'],
            description='Only choose ekf with cuVSLAM publish_odom_to_base_tf disabled.'),
        arg('visual_odom_topic', default_value='/visual_slam/tracking/odometry'),
        arg('wheel_odom_topic', default_value=''),
        arg('imu_topic', default_value=''),
        arg('depth_topic', default_value='/camera/depth/image_raw'),
        arg('camera_info_topic', default_value='/camera/depth/camera_info'),
        arg('slice_topic', default_value='/nvblox_node/static_map_slice'),
        arg('grid_topic', default_value='', description='Optional live odom-frame OccupancyGrid.'),
        arg('map', default_value='', description='Use a saved map YAML instead of a live slice.'),
        arg('localization', default_value='amcl', choices=['amcl', 'external'],
            description='For saved maps only. Ensure just one map -> odom publisher.'),
        arg('planner', default_value='omni', choices=['hybrid', 'omni']),
        arg('autostart', default_value='true', choices=['true', 'false']),
        arg('set_initial_pose', default_value='false', choices=['true', 'false']),
        arg('initial_x', default_value='0.0'), arg('initial_y', default_value='0.0'),
        arg('initial_yaw', default_value='0.0'),
        OpaqueFunction(function=_launch),
    ])
