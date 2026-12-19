# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Configure the FLOW world's selected sensor without changing its source file."""

import math
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


SENSOR_ARGUMENTS = {
    'robot_model': ('auto', 'Select auto, lab_twin, manipulation or simple fixed geometry.'),
    'sensor': ('camera', 'Gazebo sensing source: camera or legacy lidar.'),
    'use_imu': ('true', 'Fuse camera gyro with wheel odometry; false uses raw wheel odometry.'),
    'camera_backend': ('cpu', 'Camera simulation: cpu ray casting or rendered depth.'),
    'camera_ray_width': ('80', 'CPU camera horizontal ray samples (not image resolution).'),
    'camera_ray_height': ('45', 'CPU camera vertical ray samples (not image resolution).'),
    'camera_x': ('0.3075', 'Camera center X with housing front flush to the carriage.'),
    'camera_y': ('0.0', 'Camera reference Y offset in metres.'),
    'camera_z': ('0.3205', 'Camera center height in metres on the FLOW deck.'),
    'camera_roll': ('0.0', 'Camera mount roll in radians.'),
    'camera_pitch': ('auto', 'Downward pitch in radians, or auto for ground coverage.'),
    'camera_yaw': ('0.0', 'Camera mount yaw in radians; zero faces +X.'),
    'camera_hfov': ('90.0', 'Gemini 335L nominal depth horizontal field of view in degrees.'),
    'camera_vfov': ('65.0', 'Gemini 335L nominal depth vertical field of view in degrees.'),
    'camera_image_width': ('1280', 'Depth image width in pixels.'),
    'camera_image_height': ('800', 'Depth image height in pixels.'),
    'camera_fps': ('30.0', 'Requested depth camera frames per simulated second.'),
    'camera_ground_distance': ('1.0', 'Ground distance beyond the front edge for auto pitch.'),
    'camera_near': ('0.25', 'Simulated near clip; Gemini 335L ideal-range minimum in metres.'),
    'camera_far': ('6.0', 'Simulated far clip; Gemini 335L ideal-range maximum in metres.'),
    'gui': ('true', 'Open Gazebo GUI; false uses headless rendering.'),
}
CAMERA_POSE_ARGUMENTS = (
    'robot_model', 'camera_x', 'camera_y', 'camera_z',
    'camera_roll', 'camera_pitch', 'camera_yaw',
    'camera_hfov', 'camera_vfov', 'camera_ground_distance',
    'camera_image_width', 'camera_image_height',
)
DEPTH_TOPIC = '/model/flow_base/camera/depth/image_raw'
INFO_TOPIC = '/model/flow_base/camera/depth/camera_info'
POINTS_TOPIC = DEPTH_TOPIC + '/points'
IMU_TOPIC = '/model/flow_base/camera/imu'
RAIL_COMMAND_TOPIC = '/model/flow_base/rail/cmd_pos'


def sensor_launch_arguments():
    """Declare the same sensor and mount arguments at every launch entry point."""
    return [
        DeclareLaunchArgument(
            name, default_value=default, description=description,
            **({'choices': ['auto', 'lab_twin', 'simple', 'manipulation']}
               if name == 'robot_model' else
               {'choices': ['lidar', 'camera']} if name == 'sensor' else
               {'choices': ['cpu', 'render']} if name == 'camera_backend' else {}))
        for name, (default, description) in SENSOR_ARGUMENTS.items()
    ]


def sensor_launch_configurations():
    """Forward the selected sensor settings to an included launch file."""
    return {name: LaunchConfiguration(name) for name in SENSOR_ARGUMENTS}


def _finite_cpu_floor(world):
    """Avoid DART's 2100 m plane box and its inaccurate Bullet ray intersections."""
    collision = world.find("model[@name='ground_plane']/link/collision")
    if collision is None:
        return
    plane = collision.find('geometry/plane')
    if plane is None:
        return
    normal = [float(v) for v in plane.findtext('normal', '0 0 1').split()]
    if normal != [0, 0, 1]:
        raise ValueError('CPU mode requires a +Z ground plane or explicit floor collision mesh')
    size = [float(v) for v in plane.findtext('size', '100 100').split()]
    if len(size) != 2 or not all(math.isfinite(v) and v > 0 for v in size):
        raise ValueError('CPU floor requires two positive finite dimensions')
    pose = collision.find('pose')
    if pose is None:
        pose = ET.SubElement(collision, 'pose')
        pose.text = '0 0 0 0 0 0'
    values = [float(v) for v in pose.text.split()]
    if len(values) != 6 or pose.get('rotation_format', 'euler_rpy') != 'euler_rpy':
        raise ValueError('CPU floor collision pose must use six xyz/rpy values')
    roll, pitch, yaw = values[3:]
    if pose.get('degrees', 'false').lower() == 'true':
        roll, pitch, yaw = map(math.radians, (roll, pitch, yaw))
    # Move the slab center 0.1 m along the negative collision-local normal;
    # its top surface is exactly the original plane, even for a tilted pose.
    direction = (
        math.cos(yaw) * math.sin(pitch) * math.cos(roll) + math.sin(yaw) * math.sin(roll),
        math.sin(yaw) * math.sin(pitch) * math.cos(roll) - math.cos(yaw) * math.sin(roll),
        math.cos(pitch) * math.cos(roll),
    )
    for axis in range(3):
        values[axis] -= 0.1 * direction[axis]
    pose.text = ' '.join(str(v) for v in values)
    geometry = collision.find('geometry')
    geometry.remove(plane)
    ET.SubElement(ET.SubElement(geometry, 'box'), 'size').text = f'{size[0]} {size[1]} 0.2'


def _copy_geometry(target, source_link, share):
    """Copy URDF visuals and collisions into an SDF link, posed from navigation_base."""
    for kind in ('visual', 'collision'):
        for source in source_link.findall(kind):
            item = ET.SubElement(target, kind, name=source.get('name') + '_' + kind)
            origin = source.find('origin')
            ET.SubElement(item, 'pose', relative_to='navigation_base').text = (
                origin.get('xyz') + ' ' + origin.get('rpy'))
            geometry = ET.SubElement(item, 'geometry')
            mesh = source.find('geometry/mesh')
            if mesh is None:
                ET.SubElement(ET.SubElement(geometry, 'box'), 'size').text = (
                    source.find('geometry/box').get('size'))
            else:
                path = share / mesh.get('filename').removeprefix('package://robot_description/')
                if not path.is_file():
                    raise FileNotFoundError(path)
                shape = ET.SubElement(geometry, 'mesh')
                ET.SubElement(shape, 'uri').text = path.as_uri()
                ET.SubElement(shape, 'scale').text = mesh.get('scale', '1 1 1')
            if kind == 'visual':
                material = ET.SubElement(item, 'material')
                for tag in ('ambient', 'diffuse'):
                    ET.SubElement(material, tag).text = source.find('material/color').get('rgba')


def _apply_travel_geometry(model, chassis, base):
    """Use URDF travel visuals and box collisions while retaining drive physics."""
    share = Path(get_package_share_directory('robot_description'))
    for link in model.findall('link'):
        if link == chassis or link.get('name').endswith('_wheel'):
            for visual in link.findall('visual'):
                link.remove(visual)
    chassis.remove(chassis.find('collision'))
    _copy_geometry(chassis, base, share)


def _apply_rail(model, robot, base_link='base_link'):
    """
    Add the lift-carried parts as a prismatic link with a position controller.

    Joint position zero is the exported travel pose. Returns the joint limits
    (lower, upper) in metres, or None when the description has no rail.
    """
    carriage = robot.find("link[@name='rail_carriage']")
    joint = robot.find("joint[@name='linear_rail']")
    if carriage is None or joint is None:
        return None
    limit = joint.find('limit')
    lower, upper = float(limit.get('lower')), float(limit.get('upper'))
    effort, speed = float(limit.get('effort')), float(limit.get('velocity'))
    if not (math.isfinite(lower + upper + effort + speed) and lower < 0 < upper
            and effort > 0 and speed > 0):
        raise ValueError('linear_rail needs finite limits around the exported pose')
    share = Path(get_package_share_directory('robot_description'))
    link = ET.SubElement(model, 'link', name='rail_carriage')
    ET.SubElement(link, 'pose', relative_to='navigation_base').text = '0 0 0 0 0 0'
    inertial = carriage.find('inertial')
    values = inertial.find('inertia').attrib
    mass = ET.SubElement(ET.SubElement(link, 'inertial'), 'mass')
    mass.text = inertial.find('mass').get('value')
    body = link.find('inertial')
    ET.SubElement(body, 'pose').text = inertial.find('origin').get('xyz') + ' 0 0 0'
    tensor = ET.SubElement(body, 'inertia')
    for key in ('ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz'):
        ET.SubElement(tensor, key).text = values[key]
    _copy_geometry(link, carriage, share)
    sdf_joint = ET.SubElement(model, 'joint', name='linear_rail', type='prismatic')
    ET.SubElement(sdf_joint, 'parent').text = base_link
    ET.SubElement(sdf_joint, 'child').text = 'rail_carriage'
    axis = ET.SubElement(sdf_joint, 'axis')
    ET.SubElement(axis, 'xyz').text = '0 0 1'
    sdf_limit = ET.SubElement(axis, 'limit')
    for tag, value in (('lower', lower), ('upper', upper), ('effort', effort),
                       ('velocity', speed)):
        ET.SubElement(sdf_limit, tag).text = str(value)
    ET.SubElement(ET.SubElement(axis, 'dynamics'), 'damping').text = '50'
    # A force controller holds the 21 kg carriage against gravity; the
    # integral term removes the sag that proportional control alone leaves.
    controller = ET.SubElement(
        model, 'plugin', filename='gz-sim-joint-position-controller-system',
        name='gz::sim::systems::JointPositionController')
    for tag, value in (('joint_name', 'linear_rail'), ('topic', RAIL_COMMAND_TOPIC),
                       ('initial_position', 0.0),
                       ('p_gain', 8000), ('i_gain', 2000), ('d_gain', 600),
                       ('i_max', 300), ('i_min', -300),
                       ('cmd_max', effort), ('cmd_min', -effort)):
        ET.SubElement(controller, tag).text = str(value)
    state = ET.SubElement(
        model, 'plugin', filename='gz-sim-joint-state-publisher-system',
        name='gz::sim::systems::JointStatePublisher')
    ET.SubElement(state, 'joint_name').text = 'linear_rail'
    return lower, upper


def configure_sensor_world(world_path, robot_description, sensor,
                           horizontal_fov=90.0, near=0.25, far=6.0,
                           image_width=1280, image_height=800,
                           vertical_fov=65.0, fps=30.0,
                           camera_backend='cpu', ray_width=80, ray_height=45,
                           imu_enabled=False):
    """Create a run-specific world with one sensing source and matching camera TF."""
    if sensor not in ('lidar', 'camera'):
        raise ValueError('sensor must be lidar or camera')
    if camera_backend not in ('cpu', 'render'):
        raise ValueError('camera_backend must be cpu or render')
    if (any(not isinstance(size, int) or size <= 0 for size in (ray_width, ray_height))
            or ray_width * ray_height > 1048576):
        raise ValueError('CPU camera ray dimensions must be positive; at most 1048576 rays')
    if not all(math.isfinite(value)
               for value in (horizontal_fov, vertical_fov, near, far, fps)):
        raise ValueError('camera FOV, clipping distances, and FPS must be finite')
    if not (0.0 < horizontal_fov < 180.0 and 0.0 < vertical_fov < 180.0
            and 0.0 < near < far and fps > 0.0):
        raise ValueError('camera requires FOVs in (0, 180), 0 < near < far, and FPS > 0')
    if any(not isinstance(size, int) or size <= 0
           for size in (image_width, image_height)):
        raise ValueError('camera image dimensions must be positive integers')

    # Preserve Gazebo's namespaced friction attributes and world/maze geometry.
    ET.register_namespace('gz', 'http://gazebosim.org/schema')
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    world_path = Path(world_path).resolve()
    tree = ET.parse(world_path, parser=parser)
    model = tree.find("./world/model[@name='flow_base']")
    if model is None:
        raise ValueError('world must contain a model named flow_base')
    chassis = model.find("link[@name='base_link']")
    lidar_link = model.find("link[@name='laser_link']")
    if chassis is None or lidar_link is None:
        raise ValueError('FLOW world must contain base_link and laser_link')

    robot = ET.fromstring(robot_description)
    mount = robot.find("joint[@name='base_link_to_camera_link']/origin")
    body = robot.find("link[@name='camera_link']/visual")
    if mount is None or body is None:
        raise ValueError('robot description must contain the Gemini 335L camera mount')
    pose_values = (mount.get('xyz') + ' ' + mount.get('rpy')).split()
    if len(pose_values) != 6 or not all(
            math.isfinite(float(value)) for value in pose_values):
        raise ValueError('camera mount must contain six finite pose values')

    # ROS base_footprint/base_link is on the ground (planar odometry has Z=0).
    # The FLOW SDF model origin is at the wheel centers, one radius above it.
    wheel_radius = float(model.findtext(
        "plugin[@name='gz::sim::systems::MecanumDrive']/wheel_radius", 'nan'))
    if not math.isfinite(wheel_radius) or wheel_radius <= 0:
        raise ValueError('FLOW world must define a positive MecanumDrive wheel_radius')
    navigation_frame = ET.SubElement(
        model, 'frame', name='navigation_base', attached_to='base_link')
    ET.SubElement(navigation_frame, 'pose', relative_to='__model__').text = (
        f'0 0 {-wheel_radius} 0 0 0')
    base = robot.find("link[@name='base_link']")
    boxes = ['camera_shelf']
    if base.find('visual/geometry/mesh') is not None:
        _apply_travel_geometry(model, chassis, base)
        _apply_rail(model, robot)
    else:
        boxes.extend(['rail_support_link', 'arm_rail_link'])
    for link_name in boxes:
        link = robot.find(f"link[@name='{link_name}']")
        joint = robot.find(f"joint[@name='base_link_to_{link_name}']/origin")
        if link is None or joint is None:
            raise ValueError(f'robot description must contain fixed {link_name}')
        frame = ET.SubElement(model, 'frame', name=link_name, attached_to='base_link')
        ET.SubElement(frame, 'pose', relative_to='navigation_base').text = (
            joint.get('xyz') + ' ' + joint.get('rpy'))
        for kind in ('visual', 'collision'):
            # The shelf and housing sit at the ray origin. Keep both visual-only
            # in Gazebo to avoid near-field Bullet ray artifacts.
            if link_name == 'camera_shelf' and kind == 'collision':
                continue
            source = link.find(kind)
            target = ET.SubElement(chassis, kind, name=link_name + '_' + kind)
            origin = source.find('origin')
            ET.SubElement(target, 'pose', relative_to=link_name).text = (
                origin.get('xyz') + ' ' + origin.get('rpy'))
            geometry = ET.SubElement(target, 'geometry')
            ET.SubElement(ET.SubElement(geometry, 'box'), 'size').text = (
                source.find('geometry/box').get('size'))
            if kind == 'visual':
                material = ET.SubElement(target, 'material')
                for tag in ('ambient', 'diffuse'):
                    ET.SubElement(material, tag).text = '0.35 0.38 0.42 1'
    camera_frame = ET.SubElement(
        model, 'frame', name='camera_link', attached_to='base_link')
    ET.SubElement(camera_frame, 'pose', relative_to='navigation_base').text = (
        mount.get('xyz') + ' ' + mount.get('rpy'))
    visual = ET.SubElement(chassis, 'visual', name='gemini_335l_body')
    origin = body.find('origin')
    ET.SubElement(visual, 'pose', relative_to='camera_link').text = (
        origin.get('xyz') + ' ' + origin.get('rpy'))
    geometry = ET.SubElement(visual, 'geometry')
    box = ET.SubElement(geometry, 'box')
    ET.SubElement(box, 'size').text = body.find('geometry/box').get('size')
    material = ET.SubElement(visual, 'material')
    for tag in ('ambient', 'diffuse'):
        ET.SubElement(material, tag).text = '0.65 0.65 0.68 1'

    if sensor == 'camera':
        for lidar in list(lidar_link.findall('sensor')):
            lidar_link.remove(lidar)

    if sensor == 'camera' and camera_backend == 'cpu':
        # The physics ray query uses current collision geometry, including moved
        # and newly inserted objects. No depth camera or GPU lidar is created.
        world = tree.find('world')
        _finite_cpu_floor(world)
        for plugin in list(world.findall('plugin')):
            if plugin.get('name') == 'gz::sim::systems::Sensors':
                world.remove(plugin)
        plugin = ET.SubElement(model, 'plugin', filename='libflow_cpu_camera.so',
                               name='robot_cpu_camera::CpuCamera')
        pose_values = [float(value) for value in pose_values]
        pose_values[2] -= wheel_radius
        for tag, value in {
                'pose': ' '.join(str(value) for value in pose_values),
                'topic': POINTS_TOPIC,
                'width': ray_width, 'height': ray_height,
                'hfov': math.radians(horizontal_fov),
                'vfov': math.radians(vertical_fov),
                'near': near, 'far': far, 'update_rate': fps,
        }.items():
            ET.SubElement(plugin, tag).text = str(value)

    if sensor == 'camera' and camera_backend == 'render':
        camera_sensor = ET.SubElement(
            chassis, 'sensor', name='gemini_335l_depth', type='depth_camera')
        ET.SubElement(camera_sensor, 'pose', relative_to='camera_link').text = (
            '0 0 0 0 0 0')
        ET.SubElement(camera_sensor, 'topic').text = DEPTH_TOPIC
        ET.SubElement(camera_sensor, 'update_rate').text = str(fps)
        ET.SubElement(camera_sensor, 'always_on').text = 'true'
        camera = ET.SubElement(camera_sensor, 'camera')
        ET.SubElement(camera, 'horizontal_fov').text = str(
            math.radians(horizontal_fov))
        ET.SubElement(camera, 'optical_frame_id').text = (
            'camera_depth_optical_frame')
        ET.SubElement(camera, 'camera_info_topic').text = INFO_TOPIC
        image = ET.SubElement(camera, 'image')
        ET.SubElement(image, 'width').text = str(image_width)
        ET.SubElement(image, 'height').text = str(image_height)
        ET.SubElement(image, 'format').text = 'R_FLOAT32'
        # Independent focal lengths approximate both nominal Gemini 335L FOVs
        # at 1280x800; hardware uses its calibrated stereo depth intrinsics.
        lens = ET.SubElement(camera, 'lens')
        intrinsics = ET.SubElement(lens, 'intrinsics')
        for tag, value in {
                'fx': image_width / (2.0 * math.tan(math.radians(horizontal_fov) / 2.0)),
                'fy': image_height / (2.0 * math.tan(math.radians(vertical_fov) / 2.0)),
                'cx': image_width / 2.0, 'cy': image_height / 2.0, 's': 0.0,
        }.items():
            ET.SubElement(intrinsics, tag).text = str(value)
        clip = ET.SubElement(camera, 'clip')
        ET.SubElement(clip, 'near').text = str(near)
        ET.SubElement(clip, 'far').text = str(far)

    if imu_enabled:
        # The dedicated Imu system is physics based and does not render images.
        world = tree.find('world')
        ET.SubElement(world, 'plugin', filename='gz-sim-imu-system',
                      name='gz::sim::systems::Imu')
        imu = ET.SubElement(chassis, 'sensor', name='gemini_335l_imu', type='imu')
        ET.SubElement(imu, 'pose', relative_to='camera_link').text = '0 0 0 0 0 0'
        ET.SubElement(imu, 'topic').text = IMU_TOPIC
        ET.SubElement(imu, 'update_rate').text = '100'
        ET.SubElement(imu, 'always_on').text = 'true'
        settings = ET.SubElement(imu, 'imu')
        for quantity, deviation in [('angular_velocity', 0.001), ('linear_acceleration', 0.01)]:
            axes = ET.SubElement(settings, quantity)
            for axis in ('x', 'y', 'z'):
                noise = ET.SubElement(ET.SubElement(axes, axis), 'noise', type='gaussian')
                ET.SubElement(noise, 'mean').text = '0'
                ET.SubElement(noise, 'stddev').text = str(deviation)

    output_dir = Path(tempfile.mkdtemp(prefix='flow_sensors_'))
    output_path = output_dir / world_path.name
    tree.write(output_path, encoding='utf-8', xml_declaration=True)
    return output_path
