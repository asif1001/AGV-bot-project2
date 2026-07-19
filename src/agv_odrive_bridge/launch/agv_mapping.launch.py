"""Launch SLAM Toolbox against the running AGV base and LiDAR services."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Create the online asynchronous mapping launch description."""
    share = Path(get_package_share_directory('agv_odrive_bridge'))
    default_params = str(share / 'config' / 'slam_toolbox_mapping.yaml')

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'slam_params_file',
                default_value=default_params,
                description='SLAM Toolbox mapping parameter file',
            ),
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='false',
                description='Use simulation clock',
            ),
            Node(
                package='slam_toolbox',
                executable='async_slam_toolbox_node',
                name='slam_toolbox',
                output='screen',
                parameters=[
                    LaunchConfiguration('slam_params_file'),
                    {'use_sim_time': LaunchConfiguration('use_sim_time')},
                ],
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_slam',
                output='screen',
                parameters=[
                    {'use_sim_time': LaunchConfiguration('use_sim_time')},
                    {'autostart': True},
                    {'node_names': ['slam_toolbox']},
                ],
            ),
            Node(
                package='agv_odrive_bridge',
                executable='mapping_web_server',
                name='mapping_web_server',
                output='screen',
            ),
        ]
    )
