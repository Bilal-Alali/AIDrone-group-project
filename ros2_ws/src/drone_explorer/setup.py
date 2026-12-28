from glob import glob

from setuptools import find_packages, setup

package_name = 'drone_explorer'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.lua')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Wiame Jiber',
    maintainer_email='jiberw@gmail.com',
    description='Aufgabe 4: Frontier-basierte Erkundung auf einer live wachsenden Karte (/map)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'explorer = drone_explorer.explorer_node:main',
            'path_follower = drone_explorer.path_follower_node:main',
            'test_map = drone_explorer.test_map_node:main',
        ],
    },
)
