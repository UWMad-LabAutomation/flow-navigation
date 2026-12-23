from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'robot_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml') + glob('config/*.rviz')),
        (os.path.join('share', package_name, 'behavior_trees'),
            glob('behavior_trees/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='zach gaier',
    maintainer_email='zachgaier5@gmail.com',
    description='Holonomic Nav2 and RViz bringup for the FLOW base.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'depth_view = robot_navigation.depth_view:main',
            'dock_manager = robot_navigation.dock_manager:main',
            'isaac_inputs = robot_navigation.isaac_inputs:main',
            'localization_scan = robot_navigation.localization_scan:main',
            'mode_manager = robot_navigation.mode_manager:main',
            'planar_velocity_limiter = robot_navigation.planar_velocity_limiter:main',
            'rail_controller = robot_navigation.rail_controller:main',
        ],
    },
)
