# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Check camera geometry and preservation of generated mazes."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
from robot_simulation.maze_generator import generate_artifacts
from robot_simulation.sensor_configuration import configure_sensor_world
import xacro


SOURCE = Path(__file__).resolve().parents[2]
WORLD = SOURCE / 'robot_simulation/worlds/flow_base.sdf'
DESCRIPTION = SOURCE / 'robot_description/urdf/flow_base.urdf.xacro'


def description(**pose):
    """Expand the real description with the requested mount pose."""
    return xacro.process_file(str(DESCRIPTION), mappings=pose).toxml()


def test_swerve_actuator_patch():
    """Only the generated swerve world bypasses the second acceleration limiter."""
    drive = "world/model/plugin[@name='gz::sim::systems::MecanumDrive']"
    world = configure_sensor_world(WORLD, description(), swerve=True)
    patched = ET.parse(world).find(drive)
    original = ET.parse(WORLD).find(drive)
    assert patched.findtext('topic') == '/model/flow_base/swerve_cmd_vel'
    assert original.findtext('topic') == '/model/flow_base/cmd_vel'
    for name in ('min_acceleration', 'max_acceleration'):
        assert patched.find(name) is None and original.find(name) is not None


def test_camera_pose_and_fov_follow_arguments():
    """The depth camera must use the same pose as TF, including height and pitch."""
    robot_xml = description(camera_x='0.15', camera_z='1.4', camera_pitch='0.3')
    configured = configure_sensor_world(
        WORLD, robot_xml, horizontal_fov=90, vertical_fov=60, fps=15, batch_rays=True)
    tree = ET.parse(configured)
    frame = tree.find("world/model/frame[@name='camera_link']/pose")
    assert frame.get('relative_to') == 'navigation_base'
    ground_frame = tree.find("world/model/frame[@name='navigation_base']/pose")
    assert ground_frame.get('relative_to') == '__model__'
    assert [float(value) for value in ground_frame.text.split()] == [0, 0, -0.08, 0, 0, 0]
    assert [float(value) for value in frame.text.split()] == [0.15, 0, 1.4, 0, 0.3, 0]
    uri = tree.findtext("world/model/link/visual[@name='gemini_335l_body']/geometry/mesh/uri")
    assert uri.endswith('/meshes/gemini_335l.dae')
    collision = ET.fromstring(robot_xml).find("link[@name='camera_link']/collision/geometry/box")
    assert [float(v) for v in collision.get('size').split()] == [.027, .124, .029]
    plugin = tree.find("world/model/plugin[@name='robot_gpu_camera::GpuCamera']")
    assert math.degrees(float(plugin.findtext('vfov'))) == pytest.approx(60)
    assert float(plugin.findtext('update_rate')) == 15
    assert plugin.findtext('batch_rays') == 'true'


@pytest.mark.parametrize('height,hfov,vfov', [(1.25, 90, 65), (1.5, 90, 65), (2.0, 90, 60)])
def test_auto_pitch_sees_ground_one_metre_past_front(height, hfov, vfov):
    """The lowest center-column ray must reach the requested ground point."""
    robot = ET.fromstring(description(
        camera_z=str(height), camera_hfov=str(hfov),
        camera_vfov=str(vfov)))
    mount = robot.find("joint[@name='base_link_to_camera_link']/origin")
    pitch = float(mount.get('rpy').split()[1])
    half_vfov = math.radians(vfov) / 2
    ground_x = float(mount.get('xyz').split()[0]) + height / math.tan(pitch + half_vfov)
    assert ground_x - 0.54 / 2 == pytest.approx(1.0)
    scan = robot.find("joint[@name='base_link_to_camera_scan_frame']/origin")
    assert [float(value) for value in scan.get('rpy').split()] == [0, 0, 0]
    assert float(scan.get('xyz').split()[2]) == pytest.approx(0.22)


def test_camera_imu_uses_mount_without_rendering():
    """The physics IMU and ROS frame must use the same adjustable camera mount."""
    robot_xml = description(camera_z='1.5', camera_pitch='0.3', camera_roll='0.1')
    configured = configure_sensor_world(WORLD, robot_xml, imu_enabled=True)
    tree = ET.parse(configured)
    imu = tree.find("world/model/link/sensor[@type='imu']")
    assert imu is not None
    assert imu.find('pose').get('relative_to') == 'camera_link'
    assert imu.findtext('update_rate') == '100'
    assert imu.findtext('imu/angular_velocity/z/noise/stddev') == '0.001'
    assert tree.find("world/plugin[@name='gz::sim::systems::Imu']") is not None
    assert tree.find("world/plugin[@name='gz::sim::systems::Sensors']") is None
    robot = ET.fromstring(robot_xml)
    joint = robot.find("joint[@name='camera_link_to_imu_frame']")
    assert joint.find('parent').get('link') == 'camera_link'
    assert joint.find('origin').get('rpy') == '0 0 0'


def test_driver_can_own_nominal_camera_frames():
    """Hardware driver extrinsics must not compete with simulated camera frames."""
    robot = ET.fromstring(description(camera_nominal_depth_frames='false'))
    assert robot.find("link[@name='camera_imu_frame']") is None
    assert robot.find("link[@name='camera_depth_frame']") is None


def test_cpu_camera_preserves_world_without_rendered_sensors(tmp_path):
    """CPU mode samples the same world without a renderer."""
    artifacts = generate_artifacts(WORLD, tmp_path, width=5, height=5, seed=19)
    before = ET.parse(artifacts['world'])
    configured = configure_sensor_world(
        artifacts['world'], description(camera_z='1.5', camera_pitch='0.3'),
        ray_width=80, ray_height=45, fps=20)
    tree = ET.parse(configured)
    assert tree.findall('.//sensor') == []
    assert tree.find("world/plugin[@name='gz::sim::systems::Sensors']") is None
    floor = tree.find("world/model[@name='ground_plane']/link/collision")
    assert floor.find('geometry/plane') is None
    assert [float(v) for v in floor.findtext('geometry/box/size').split()] == [100, 100, 0.2]
    assert [float(v) for v in floor.findtext('pose').split()] == [0, 0, -0.1, 0, 0, 0]
    original_floor = before.find("world/model[@name='ground_plane']/link/collision/geometry/plane")
    assert original_floor is not None
    plugin = tree.find("world/model/plugin[@name='robot_gpu_camera::GpuCamera']")
    assert plugin.findtext('batch_rays') == 'false'
    assert plugin is not None
    assert plugin.findtext('width') == '80'
    assert plugin.findtext('height') == '45'
    assert plugin.findtext('update_rate') == '20'
    assert [float(v) for v in plugin.findtext('pose').split()] == [0.3075, 0, 1.42, 0, 0.3, 0]
    assert math.degrees(float(plugin.findtext('hfov'))) == pytest.approx(90)
    assert math.degrees(float(plugin.findtext('vfov'))) == pytest.approx(65)
    assert float(plugin.findtext('near')) == 0.25
    assert float(plugin.findtext('far')) == 6.0
    for xpath in ('world/physics', "world/model[@name='maze_walls']",
                  "world/model[@name='flow_base']/pose",
                  "world/model/plugin[@name='gz::sim::systems::MecanumDrive']"):
        assert ET.tostring(tree.find(xpath)) == ET.tostring(before.find(xpath))


@pytest.mark.parametrize('options', [
    {'horizontal_fov': 180},
    {'near': 4, 'far': 3},
    {'horizontal_fov': float('nan')},
    {'vertical_fov': 0},
    {'vertical_fov': float('nan')},
    {'fps': 0},
    {'fps': float('inf')},
    {'ray_width': 0},
    {'ray_height': 1.5},
    {'ray_width': 2000, 'ray_height': 2000},
])
def test_invalid_camera_options_are_rejected(options):
    """Reject invalid choices before starting Gazebo."""
    with pytest.raises(ValueError):
        configure_sensor_world(WORLD, description(), **options)
