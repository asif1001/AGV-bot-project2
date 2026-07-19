"""
Full AGV stack for boot: base (motion), description, SLAM, and web UI.

LiDAR is provided by the separate agv-lidar.service, so start_lidar is false
here to keep a single /scan publisher.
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
