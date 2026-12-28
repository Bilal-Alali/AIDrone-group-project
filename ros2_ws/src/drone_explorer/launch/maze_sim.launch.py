"""Labyrinth-Simulation komplett starten (NUR Simulation, nicht die echte Drohne).

Startet Gazebo + ArduPilot SITL, Cartographer, RViz, den Explorer und den Wegfolger.
    ros2 launch drone_explorer maze_sim.launch.py
Ohne selbststaendigen Flug:
    ros2 launch drone_explorer maze_sim.launch.py fly:=false
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM_TIME = {'use_sim_time': True}


def generate_launch_description():
    share = Path(get_package_share_directory('drone_explorer'))
    bringup = Path(get_package_share_directory('ardupilot_gz_bringup'))

    # use_gz_tf=false: die Position in /tf kommt nur von Cartographer.
    maze = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(bringup / 'launch' / 'iris_maze.launch.py')),
        launch_arguments={'rviz': 'false', 'lidar_dim': '2', 'use_gz_tf': 'false'}.items(),
    )

    slam = [
        Node(package='cartographer_ros', executable='cartographer_node', output='log',
             arguments=['-configuration_directory', str(share / 'config'),
                        '-configuration_basename', 'maze_sim.lua'],
             parameters=[SIM_TIME], remappings=[('odom', 'odometry')]),
        Node(package='cartographer_ros', executable='cartographer_occupancy_grid_node',
             output='log', parameters=[SIM_TIME, {'resolution': 0.05}]),
    ]
    explorer = [
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', str(share / 'rviz' / 'explorer.rviz')], parameters=[SIM_TIME]),
        Node(package='drone_explorer', executable='explorer', output='screen',
             parameters=[SIM_TIME]),
        Node(package='drone_explorer', executable='path_follower', output='screen',
             parameters=[SIM_TIME], condition=IfCondition(LaunchConfiguration('fly'))),
    ]

    return LaunchDescription([
        DeclareLaunchArgument('fly', default_value='true',
                              description='Simulierte Drohne selbst fliegen lassen'),
        # Grafikkarte statt CPU benutzen (WSL)
        SetEnvironmentVariable('GALLIUM_DRIVER', 'd3d12'),
        maze,
        # Gazebo braucht etwas Zeit, bis Uhr, Laser und Odometrie laufen
        TimerAction(period=20.0, actions=slam + explorer),
    ])
