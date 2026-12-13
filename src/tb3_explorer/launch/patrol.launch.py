# Gazebo + Nav2
# ros2 launch tb3_explorer patrol.launch.py
# ros2 launch tb3_explorer patrol.launch.py map:=/path/ke/peta.yaml

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    os.environ.setdefault('TURTLEBOT3_MODEL', 'waffle')

    pkg = get_package_share_directory('tb3_explorer')
    nav2_launch = os.path.join(
        get_package_share_directory('turtlebot3_navigation2'), 'launch', 'navigation2.launch.py')
    map_yaml = LaunchConfiguration('map')

    nav2_args = {'map': map_yaml, 'use_sim_time': 'True'}
    nav2_params = os.path.join(pkg, 'config', 'nav2.yaml')
    if os.path.exists(nav2_params):
        nav2_args['params_file'] = nav2_params

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'gudang.yaml'),
                              description='Peta hasil Fase 1 (.yaml)'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim.launch.py'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch),
            launch_arguments=nav2_args.items(),
        ),
        Node(
            package='tb3_explorer', executable='patrol', name='patrol', output='screen',
            parameters=[os.path.join(pkg, 'config', 'patrol.yaml'), {'use_sim_time': True}],
        ),
    ])
