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
    zip_safe=True,
    maintainer='Zach Gaier',
    maintainer_email='zachgaier5@gmail.com',
    description='Reserved for LinearBot hardware bringup.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
)
