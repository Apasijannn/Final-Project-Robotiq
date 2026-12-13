"""Fase 1: Gazebo + SLAM Toolbox + node explorer + RViz. Satu perintah:

    ros2 launch tb3_explorer explore.launch.py

Setelah peta lengkap, simpan dari terminal lain:
    ros2 run nav2_map_server map_saver_cli -f ~/robotika_ws/src/tb3_explorer/maps/gudang
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('tb3_explorer')
    slam_launch = os.path.join(
        get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')
    rviz_config = os.path.join(
        get_package_share_directory('nav2_bringup'), 'rviz', 'nav2_default_view.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('auto_explore', default_value='true',
                              description='false = jalankan tanpa explorer (pakai teleop)'),
        DeclareLaunchArgument('slam_params', default_value=os.path.join(pkg, 'config', 'slam.yaml'),
                              description='File pengaturan SLAM Toolbox (milik #6)'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim.launch.py'))),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch),
            launch_arguments={
                'use_sim_time': 'true',
                'slam_params_file': LaunchConfiguration('slam_params'),
            }.items(),
        ),

        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
             parameters=[{'use_sim_time': True}], output='screen'),

        # Tunggu Gazebo + robot siap sebelum explorer mulai jalan.
        TimerAction(period=8.0, actions=[
            Node(
                package='tb3_explorer', executable='explorer', name='explorer', output='screen',
                parameters=[os.path.join(pkg, 'config', 'explorer.yaml'), {'use_sim_time': True}],
                condition=IfCondition(LaunchConfiguration('auto_explore')),
            ),
        ]),
    ])
