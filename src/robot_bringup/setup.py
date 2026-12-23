from setuptools import find_packages, setup

package_name = 'robot_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': [
        'flow_base_bridge = robot_bringup.flow_base_bridge:main',
    ]},
    zip_safe=True,
    maintainer='Zach Gaier',
    maintainer_email='zachgaier5@gmail.com',
    description='LinearBot hardware bringup: protocol, watchdogs, config, rail adapter.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
)
