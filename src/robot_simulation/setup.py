from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'robot_simulation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'worlds'),
            glob('worlds/*.sdf')),
        *[(os.path.join('share', package_name, folder),
           [name for name in glob(folder + '/*') if os.path.isfile(name)])
          for folder in ('worlds/lab_twin', 'worlds/lab_twin/meshes', 'worlds/lab_twin/textures')
          if os.path.isdir(folder)],
        *[(os.path.join('share', package_name, root),
           [os.path.join(root, name) for name in files])
          for root, _, files in os.walk('worlds/props') if files],
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'layouts'), glob('layouts/*.yaml')),
        (os.path.join('share', package_name), ['README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Zach Gaier',
    maintainer_email='zgaier@wisc.edu',
    description='Gazebo Harmonic simulation of the holonomic FLOW base.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'clock_relay = robot_simulation.clock_relay:main',
            'inertial_measurements = robot_simulation.inertial_measurements:main',
            'generate_maze = robot_simulation.maze_generator:main',
        ],
    },
)
