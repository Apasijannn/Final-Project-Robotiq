"""Gazebo Harmonic + world gudang + TurtleBot3 waffle. Dipakai oleh explore & patrol.

Robotnya memakai model bawaan turtlebot3_gazebo. Spawn dan bridge ditulis sendiri, karena
launch bawaannya selalu merender kamera yang tidak kita pakai (berat untuk laptop).

    gui:=false   jalankan tanpa jendela Gazebo (RViz tetap tampil), supaya lebih ringan
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Launch turtlebot3 membaca env ini saat di-load; set di proses yang sama.
    model = os.environ.setdefault('TURTLEBOT3_MODEL', 'waffle')

    pkg = get_package_share_directory('tb3_explorer')
    tb3_gazebo = get_package_share_directory('turtlebot3_gazebo')
    tb3_launch = os.path.join(tb3_gazebo, 'launch')
    gz_sim_launch = os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')

    world = LaunchConfiguration('world')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(pkg, 'worlds', 'gudang.sdf')),
        DeclareLaunchArgument('x_pose', default_value='0.0'),
        DeclareLaunchArgument('y_pose', default_value='0.0'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='false = tanpa jendela Gazebo, lebih ringan'),

        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(tb3_gazebo, 'models')),

        IncludeLaunchDescription(  # server (fisika + sensor)
            PythonLaunchDescriptionSource(gz_sim_launch),
            launch_arguments={'gz_args': ['-r -s -v2 ', world], 'on_exit_shutdown': 'true'}.items(),
        ),
        IncludeLaunchDescription(  # GUI
            PythonLaunchDescriptionSource(gz_sim_launch),
            launch_arguments={'gz_args': '-g -v2 ', 'on_exit_shutdown': 'true'}.items(),
            condition=IfCondition(LaunchConfiguration('gui')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(tb3_launch, 'robot_state_publisher.launch.py')),
            launch_arguments={'use_sim_time': 'true'}.items(),
        ),
        Node(  # munculkan robot
            package='ros_gz_sim', executable='create', output='screen',
            arguments=['-name', model, '-x', x_pose, '-y', y_pose, '-z', '0.01', '-file',
                       os.path.join(tb3_gazebo, 'models', f'turtlebot3_{model}', 'model.sdf')],
        ),
        Node(  # sambungkan topic Gazebo <-> ROS 2 (tanpa kamera)
            package='ros_gz_bridge', executable='parameter_bridge', output='screen',
            parameters=[{'config_file': os.path.join(pkg, 'config', 'bridge.yaml')}],
        ),
    ])
