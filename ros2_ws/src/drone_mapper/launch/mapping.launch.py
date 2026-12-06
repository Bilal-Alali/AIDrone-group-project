"""Handheld-/Drohnen-Kartierung mit YDLIDAR T-mini Plus, RF2O und slam_toolbox (ROS 2 Jazzy).

TF-Baum:  map --(slam_toolbox)--> odom --(rf2o)--> base_footprint --(static)--> laser_frame

Beispiele:
  ros2 launch drone_mapper mapping.launch.py
  ros2 launch drone_mapper mapping.launch.py port:=/dev/ttyUSB1 profile:=slow_indoor
  ros2 launch drone_mapper mapping.launch.py slam_params_file:=/pfad/eigene.yaml rviz:=false
  # Rosbag-Replay (kein LiDAR, Simulationszeit aus dem Bag):
  ros2 launch drone_mapper mapping.launch.py use_lidar:=false use_sim_time:=true

Nicht zusammen mit fc_odom_bridge oder mapper_node starten: beide publizieren
konkurrierende TFs (odom->base_footprint bzw. map->base_link).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition

PKG = 'drone_mapper'
PROFILES = ('handheld', 'slow_indoor', 'drone')


def _truthy(value):
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def _setup(context):
    share = get_package_share_directory(PKG)
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731

    use_sim_time = _truthy(arg('use_sim_time'))
    use_lidar = _truthy(arg('use_lidar'))
    use_filter = _truthy(arg('scan_filter'))

    profile = arg('profile')
    if profile not in PROFILES:
        raise RuntimeError(f"profile '{profile}' unbekannt, erlaubt: {', '.join(PROFILES)}")
    slam_params = arg('slam_params_file') or os.path.join(share, 'config', f'slam_{profile}.yaml')
    if not os.path.isfile(slam_params):
        raise RuntimeError(f'slam_params_file nicht gefunden: {slam_params}')

    scan_topic = '/scan_filtered' if use_filter else '/scan'
    sim = {'use_sim_time': use_sim_time}
    actions = [LogInfo(msg=f'[mapping] slam config: {slam_params} | scan: {scan_topic} | '
                           f'lidar: {use_lidar} | sim_time: {use_sim_time}')]

    if use_lidar:
        actions.append(Node(
            package='ydlidar_ros2_driver',
            executable='ydlidar_ros2_driver_node',
            name='ydlidar_ros2_driver_node',
            output='screen',
            emulate_tty=True,
            parameters=[arg('lidar_params_file'),
                        {'port': arg('port'), 'ignore_array': arg('ignore_array')}, sim],
        ))

    # base_footprint -> laser_frame (Montage des LiDAR). Beim Replay ebenfalls noetig,
    # damit Montage-Aenderungen ohne neue Aufnahme getestet werden koennen.
    actions.append(Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_to_laser',
        arguments=['--x', arg('laser_x'), '--y', arg('laser_y'), '--z', arg('laser_z'),
                   '--yaw', arg('laser_yaw'), '--roll', '0', '--pitch', '0',
                   '--frame-id', 'base_footprint', '--child-frame-id', 'laser_frame'],
        parameters=[sim],
    ))

    if use_filter:
        actions.append(Node(
            package=PKG,
            executable='scan_filter',
            name='scan_filter',
            output='screen',
            parameters=[arg('scan_filter_params'), sim],
        ))

    # RF2O liest die Laser-Montage genau einmal beim ersten Scan aus TF. Ist die statische TF
    # dann noch nicht im Buffer, rechnet RF2O mit einer ungueltigen Transformation weiter.
    # Deshalb erst starten, wenn static TF (und ggf. Filter) sicher laufen.
    rf2o = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry',
        output='screen',
        parameters=[os.path.join(share, 'config', 'rf2o.yaml'),
                    {'laser_scan_topic': scan_topic}, sim],
    )
    actions.append(TimerAction(period=2.0, actions=[rf2o]))

    # slam_toolbox ist in Jazzy ein Lifecycle-Node: configure -> activate wie im Original-Launch.
    slam = LifecycleNode(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        namespace='',
        output='screen',
        parameters=[slam_params,
                    {'use_lifecycle_manager': False, 'scan_topic': scan_topic}, sim],
    )
    configure = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(slam),
        transition_id=Transition.TRANSITION_CONFIGURE))
    activate = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=slam, start_state='configuring', goal_state='inactive',
        entities=[EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(slam),
            transition_id=Transition.TRANSITION_ACTIVATE))]))
    actions.append(TimerAction(period=3.0, actions=[slam, activate, configure]))

    return actions


def generate_launch_description():
    share = get_package_share_directory(PKG)
    args = [
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0',
                              description='Serieller Port des LiDAR'),
        DeclareLaunchArgument('profile', default_value='handheld',
                              description='slam_toolbox-Profil: ' + ' | '.join(PROFILES)),
        DeclareLaunchArgument('slam_params_file', default_value='',
                              description='Eigener Pfad zur slam_toolbox-Config (ueberschreibt profile)'),
        DeclareLaunchArgument('lidar_params_file',
                              default_value=os.path.join(share, 'config', 'ydlidar_tmini_plus.yaml'),
                              description='Treiber-Config des LiDAR'),
        DeclareLaunchArgument('ignore_array', default_value='',
                              description='Verworfene Winkelbereiche in Grad, z. B. "160,180,-180,-160"'),
        DeclareLaunchArgument('scan_filter', default_value='true',
                              description='Scan-Filter /scan -> /scan_filtered (config/scan_filter.yaml). '
                                          'Roh-/scan bleibt fuer Rosbags erhalten.'),
        DeclareLaunchArgument('scan_filter_params',
                              default_value=os.path.join(share, 'config', 'scan_filter.yaml')),
        DeclareLaunchArgument('use_lidar', default_value='true',
                              description='false fuer Rosbag-Replay'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='true fuer Rosbag-Replay mit --clock'),
        DeclareLaunchArgument('rviz', default_value='true', description='RViz2 starten'),
        DeclareLaunchArgument('rviz_config',
                              default_value=os.path.join(share, 'rviz', 'mapping.rviz')),
        DeclareLaunchArgument('laser_x', default_value='0.0'),
        DeclareLaunchArgument('laser_y', default_value='0.0'),
        DeclareLaunchArgument('laser_z', default_value='0.0'),
        DeclareLaunchArgument('laser_yaw', default_value='0.0',
                              description='Drehung des LiDAR um z in rad (0 = Kabel/Front nach vorn)'),
    ]
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='log',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )
    return LaunchDescription(args + [OpaqueFunction(function=_setup), rviz])
