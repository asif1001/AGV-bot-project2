"""
Bring up AMCL localization and Nav2 autonomous navigation on a saved map.

Command flow: planner/controller/behaviors publish to ``cmd_vel_nav``, the
collision monitor enforces a 0.25 m hard-stop zone and forwards safe commands
to the base ``/cmd_vel``. Assumes the base, LiDAR and robot description are
already running (agv-mapping-stack / agv_autostart provides those).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _read_pgm_size(pgm_path):
    """Return (width, height) of a binary or ascii PGM without extra deps."""
    with open(pgm_path, 'rb') as handle:
        tokens = []
        magic = handle.readline().strip()
        while len(tokens) < 3:
            line = handle.readline()
            if not line:
                break
            stripped = line.split(b'#', 1)[0].split()
            tokens.extend(stripped)
        width = int(tokens[0])
        height = int(tokens[1])
        return magic, width, height


def _ensure_keepout_mask(map_yaml, keepout_yaml):
    """Create an all-free keep-out mask matching the map if one is missing."""
    if os.path.isfile(keepout_yaml):
        return keepout_yaml

    import yaml

    with open(map_yaml, 'r') as handle:
        meta = yaml.safe_load(handle)
    map_dir = os.path.dirname(os.path.abspath(map_yaml))
    image_path = meta['image']
    if not os.path.isabs(image_path):
        image_path = os.path.join(map_dir, image_path)
    _, width, height = _read_pgm_size(image_path)

    base = os.path.splitext(os.path.basename(keepout_yaml))[0]
    mask_pgm = os.path.join(os.path.dirname(keepout_yaml), base + '.pgm')
    # 255 = free everywhere -> no keep-out cells until the user draws some.
    with open(mask_pgm, 'wb') as handle:
        handle.write(b'P5\n%d %d\n255\n' % (width, height))
        handle.write(b'\xff' * (width * height))

    mask_meta = {
        'image': os.path.basename(mask_pgm),
        'resolution': float(meta['resolution']),
        'origin': [float(v) for v in meta['origin']],
        'negate': 0,
        'occupied_thresh': 0.65,
        'free_thresh': 0.25,
        'mode': 'scale',
    }
    with open(keepout_yaml, 'w') as handle:
        yaml.safe_dump(mask_meta, handle, default_flow_style=False)
    return keepout_yaml


def _launch_setup(context, *args, **kwargs):
    map_yaml = LaunchConfiguration('map').perform(context)
    params_file = LaunchConfiguration('params_file').perform(context)
    keepout_mask = LaunchConfiguration('keepout_mask').perform(context)
    autostart = LaunchConfiguration('autostart').perform(context)

    if not keepout_mask:
        stem = os.path.splitext(os.path.abspath(map_yaml))[0]
        keepout_mask = stem + '.keepout.yaml'
    keepout_mask = _ensure_keepout_mask(map_yaml, keepout_mask)

    lifecycle_nodes = [
        'map_server',
        'amcl',
        # Keep-out filter publishers before costmaps that subscribe to them.
        'filter_mask_server',
        'costmap_filter_info_server',
        'controller_server',
        'planner_server',
        'bt_navigator',
    ]

    common = [params_file, {'use_sim_time': False}]
    nav_remap = [('cmd_vel', 'cmd_vel_nav')]
    share = get_package_share_directory('agv_odrive_bridge')
    bt_to_pose = os.path.join(share, 'behavior_trees', 'navigate_to_pose_simple.xml')
    bt_through = os.path.join(
        share, 'behavior_trees', 'navigate_through_poses_simple.xml'
    )

    nodes = [
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{'use_sim_time': False, 'yaml_filename': map_yaml}],
        ),
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=common,
        ),
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='filter_mask_server',
            output='screen',
            parameters=[params_file, {'use_sim_time': False},
                        {'yaml_filename': keepout_mask}],
        ),
        Node(
            package='nav2_map_server',
            executable='costmap_filter_info_server',
            name='costmap_filter_info_server',
            output='screen',
            parameters=common,
        ),
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=common,
            remappings=nav_remap,
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=common,
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[
                params_file,
                {'use_sim_time': False},
                {
                    'default_nav_to_pose_bt_xml': bt_to_pose,
                    'default_nav_through_poses_bt_xml': bt_through,
                },
            ],
        ),
        Node(
            package='nav2_collision_monitor',
            executable='collision_monitor',
            name='collision_monitor',
            output='screen',
            parameters=common,
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{'use_sim_time': False},
                        {'autostart': autostart.lower() == 'true'},
                        {'bond_timeout': 0.0},
                        {'node_names': lifecycle_nodes}],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_safety',
            output='screen',
            parameters=[{'use_sim_time': False},
                        {'autostart': autostart.lower() == 'true'},
                        {'bond_timeout': 0.0},
                        {'node_names': ['collision_monitor']}],
        ),
    ]
    return nodes


def generate_launch_description() -> LaunchDescription:
    """Create the localization + Nav2 launch description."""
    share = get_package_share_directory('agv_odrive_bridge')
    default_params = os.path.join(share, 'config', 'nav2_params.yaml')

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'map',
                default_value='/home/rpi4/rpi4_ws/maps/agv_map_checkpoint.yaml',
                description='Saved map YAML used for localization and planning',
            ),
            DeclareLaunchArgument(
                'params_file',
                default_value=default_params,
                description='Nav2 parameter file',
            ),
            DeclareLaunchArgument(
                'keepout_mask',
                default_value='',
                description='Keep-out filter mask YAML (defaults to <map>.keepout.yaml)',
            ),
            DeclareLaunchArgument(
                'autostart',
                default_value='true',
                description='Automatically transition Nav2 nodes to active',
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
