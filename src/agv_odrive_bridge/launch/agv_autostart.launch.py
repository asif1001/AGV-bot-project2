"""
Full AGV stack for boot: base (motion), description, SLAM, and web UI.

This is the ONLY launch started by agv-mapping-stack.service.

Provides:
  - /odom, /tf from odrive_base_node
  - /tf_static, /robot_description from robot_state_publisher
  - /map from slam_toolbox
  - HTTP UI on :8090 (mapping_web_server)

LiDAR (/scan) comes from the separate agv-lidar.service (start_lidar:=false).
Navigation (AMCL/Nav2) is NOT started here — use the web Navigate tab.
See docs/BOOT_STACK.md.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description() -> LaunchDescription:
    """Include the bringup and mapping launches as one boot stack."""
    share = Path(get_package_share_directory('agv_odrive_bridge'))
    bringup = str(share / 'launch' / 'agv_bringup.launch.py')
    mapping = str(share / 'launch' / 'agv_mapping.launch.py')

    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(bringup),
                launch_arguments={
                    'enable_motion': 'true',
                    'start_lidar': 'false',
                    'start_description': 'true',
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(mapping),
            ),
        ]
    )
