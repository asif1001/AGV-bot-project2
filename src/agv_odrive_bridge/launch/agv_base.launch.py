"""Launch AGV base bridge for linorobot2 (no micro-ROS)."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    pkg = Path(get_package_share_directory('agv_odrive_bridge'))
    defaults = str(pkg / 'config' / 'odrive_base.yaml')

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'params_file',
                default_value=defaults,
                description='ODrive base parameter YAML',
            ),
            DeclareLaunchArgument(
                'enable_motion',
                default_value='false',
                description='Allow /cmd_vel to move motors (keep false until ready)',
            ),
            DeclareLaunchArgument(
                'dashboard_url',
                default_value='http://127.0.0.1:8081',
                description='Dashboard HTTP base URL that owns ODrive',
            ),
            Node(
                package='agv_odrive_bridge',
                executable='odrive_base_node',
                name='agv_odrive_base',
                output='screen',
                parameters=[
                    LaunchConfiguration('params_file'),
                    {
                        'enable_motion': ParameterValue(
                            LaunchConfiguration('enable_motion'),
                            value_type=bool,
                        ),
                        'dashboard_url': LaunchConfiguration('dashboard_url'),
                    },
                ],
            ),
        ]
    )
