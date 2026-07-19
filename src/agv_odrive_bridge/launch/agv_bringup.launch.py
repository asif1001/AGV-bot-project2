"""Launch AGV base + optional description/LiDAR for linorobot2 adaptation."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg = Path(get_package_share_directory('agv_odrive_bridge'))
    base_launch = str(pkg / 'launch' / 'agv_base.launch.py')
    lidar_params = str(pkg / 'config' / 'ydlidar_x3.yaml')

    actions = [
        DeclareLaunchArgument('enable_motion', default_value='false'),
        DeclareLaunchArgument('dashboard_url', default_value='http://127.0.0.1:8081'),
        DeclareLaunchArgument(
            'start_lidar',
            default_value='false',
            description='Start YDLidar driver (false if agv-lidar.service already runs)',
        ),
        DeclareLaunchArgument(
            'start_description',
            default_value='true',
            description='Start the measured AGV frame description',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(base_launch),
            launch_arguments={
                'enable_motion': LaunchConfiguration('enable_motion'),
                'dashboard_url': LaunchConfiguration('dashboard_url'),
            }.items(),
        ),
        Node(
            condition=IfCondition(LaunchConfiguration('start_lidar')),
            package='ydlidar_ros2_driver',
            executable='ydlidar_ros2_driver_node',
            name='ydlidar_ros2_driver_node',
            output='screen',
            parameters=[lidar_params],
        ),
    ]

    desc_share = Path(get_package_share_directory('agv_description'))
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(desc_share / 'launch' / 'description.launch.py')
            ),
            condition=IfCondition(LaunchConfiguration('start_description')),
        )
    )

    return LaunchDescription(actions)
