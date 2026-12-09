from glob import glob

from setuptools import find_packages, setup

package_name = 'drone_mapper'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Drohnen-Team',
    maintainer_email='team@example.com',
    description='2D-Kartierung: LiDAR + RF2O + slam_toolbox, dazu MAVLink-Mapper',
    license='MIT',
    entry_points={
        'console_scripts': [
            'mapper_node = drone_mapper.mapper_node:main',
            'scan_filter = drone_mapper.scan_filter:main',
            'fc_odom_bridge = drone_mapper.fc_odom_bridge:main',
        ],
    },
)
