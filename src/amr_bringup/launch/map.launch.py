import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from amr_bringup.map_utils import (
    _is_true,
    create_octomap_node,
    create_pcd_map_server_node,
    resolve_map_yaml,
    resolve_pcd_file,
)


def _launch_map_nodes(context):
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')
    pkg_bringup = get_package_share_directory('amr_bringup')

    resolved_map = resolve_map_yaml(context.launch_configurations.get('map', 'auto'))
    resolved_pcd = resolve_pcd_file(context.launch_configurations.get('pcd_file', 'auto'), resolved_map)

    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('params_file')
    octomap_file = LaunchConfiguration('octomap_file')

    use_pcd_map_val = _is_true(context.launch_configurations.get('use_pcd_map', 'true'))
    use_octomap_val = _is_true(context.launch_configurations.get('use_octomap', 'false'))

    actions = [
        LogInfo(msg=f"[map.launch] Loading 2D map: {resolved_map}"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_nav2_bringup, 'launch', 'localization_launch.py')
            ),
            launch_arguments={
                'map': resolved_map,
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'params_file': params_file,
                'use_composition': 'False',
                'use_respawn': 'False'
            }.items()
        )
    ]

    if use_pcd_map_val:
        actions.append(LogInfo(msg=f"[map.launch] Publishing 3D PCD map: {resolved_pcd}"))
        actions.append(create_pcd_map_server_node(pkg_bringup, resolved_pcd))

    if use_octomap_val:
        actions.append(create_octomap_node(pkg_bringup, octomap_file, use_sim_time))

    return actions


def generate_launch_description():
    pkg_amr_navigation = get_package_share_directory('amr_navigation')

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value='auto',
            description='Map name (e.g. map_3), .yaml filename in maps/, or full path to 2D map yaml (auto = latest map)'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true'
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Automatically startup the localization and map server'
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(pkg_amr_navigation, 'config', 'nav2_params.yaml'),
            description='Full path to Nav2 parameters file'
        ),
        DeclareLaunchArgument(
            'use_pcd_map',
            default_value='true',
            description='Whether to publish 3D dense PointCloud map (.pcd) to RViz (/Laser_map)'
        ),
        DeclareLaunchArgument(
            'pcd_file',
            default_value='auto',
            description='Full path or name of .pcd 3D map file (auto = derives <map_stem>.pcd)'
        ),
        DeclareLaunchArgument(
            'use_octomap',
            default_value='false',
            description='Whether to launch OctoMap 3D visualization'
        ),
        DeclareLaunchArgument(
            'octomap_file',
            default_value='/home/gyrotronics/amr_ws/maps/my_octomap.bt',
            description='Full path to .bt OctoMap file to load for 3D navigation display'
        ),
        OpaqueFunction(function=_launch_map_nodes)
    ])
