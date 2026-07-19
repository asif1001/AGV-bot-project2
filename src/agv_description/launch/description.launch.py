"""Publish the physical AGV's static robot frame tree."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Create the AGV robot_state_publisher launch description."""
    share = Path(get_package_share_directory('agv_description'))
    xacro_file = str(share / 'urdf' / 'agv.urdf.xacro')

    arguments = [
        DeclareLaunchArgument('wheel_radius', default_value='0.0855'),
        DeclareLaunchArgument('laser_x', default_value='0.3048'),
        DeclareLaunchArgument('laser_y', default_value='0.0'),
        DeclareLaunchArgument('laser_z', default_value='0.02'),
        DeclareLaunchArgument('laser_yaw', default_value='0.0'),
    ]
    robot_description = Command(
        [
            'xacro ',
            xacro_file,
            ' wheel_radius:=',
            LaunchConfiguration('wheel_radius'),
            ' laser_x:=',
            LaunchConfiguration('laser_x'),
            ' laser_y:=',
            LaunchConfiguration('laser_y'),
            ' laser_z:=',
            LaunchConfiguration('laser_z'),
            ' laser_yaw:=',
            LaunchConfiguration('laser_yaw'),
        ]
    )

    return LaunchDescription(
        arguments
        + [
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                name='robot_state_publisher',
                output='screen',
                parameters=[{'robot_description': robot_description}],
            )
        ]
    )
