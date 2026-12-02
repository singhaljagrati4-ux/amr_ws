import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from amr_bringup.map_utils import (
    _is_true,
    create_octomap_node,
    create_pcd_map_server_node,
    resolve_map_yaml,
    resolve_pcd_file,
)


def _launch_navigation_nodes(context):
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')
    pkg_bringup = get_package_share_directory('amr_bringup')

    load_map_val = _is_true(context.launch_configurations.get('load_map', 'false'))
    use_pcd_map_val = _is_true(context.launch_configurations.get('use_pcd_map', 'false'))
    use_octomap_val = _is_true(context.launch_configurations.get('use_octomap', 'false'))
    use_rviz_val = _is_true(context.launch_configurations.get('rviz', 'true'))

    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('params_file')
    octomap_file = LaunchConfiguration('octomap_file')

    resolved_map = resolve_map_yaml(context.launch_configurations.get('map', 'auto'))
    resolved_pcd = resolve_pcd_file(context.launch_configurations.get('pcd_file', 'auto'), resolved_map)

    actions = []

    if not load_map_val:
        # Pure Navigation Stack (waits for map_server, AMCL & /Laser_map opened separately via map.launch.py)
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_nav2_bringup, 'launch', 'navigation_launch.py')
            ),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'params_file': params_file,
                'use_composition': 'False',
                'use_respawn': 'False'
            }.items()
        ))
    else:
        # Combined Bringup (Localization + Navigation) when load_map:=true
        actions.append(LogInfo(msg=f"[navigation.launch] Loading 2D map: {resolved_map}"))
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_nav2_bringup, 'launch', 'bringup_launch.py')
            ),
            launch_arguments={
                'map': resolved_map,
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'params_file': params_file,
                'use_composition': 'False',
                'use_respawn': 'False'
            }.items()
        ))

    if load_map_val or use_pcd_map_val:
        actions.append(LogInfo(msg=f"[navigation.launch] Publishing 3D PCD map: {resolved_pcd}"))
        actions.append(create_pcd_map_server_node(pkg_bringup, resolved_pcd))

    if use_octomap_val:
        actions.append(create_octomap_node(pkg_bringup, octomap_file, use_sim_time))

    if use_rviz_val:
        rviz_config_path = os.path.join(pkg_bringup, 'rviz', 'amr_system.rviz')
        actions.append(Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2_navigation',
            arguments=['-d', rviz_config_path],
            output='screen'
        ))

    return actions


def generate_launch_description():
    pkg_amr_navigation = get_package_share_directory('amr_navigation')

    return LaunchDescription([
        DeclareLaunchArgument(
            'load_map',
            default_value='false',
            description='Whether to load map and AMCL internally. Set false to open map separately via map.launch.py.'
        ),
        DeclareLaunchArgument(
            'map',
            default_value='auto',
            description='Map name (e.g. map_3), .yaml filename, or full path when load_map:=true (auto = latest map)'
        ),
        DeclareLaunchArgument(
            'use_pcd_map',
            default_value='false',
            description='Whether to publish 3D dense PointCloud map (.pcd) to RViz when load_map:=false'
        ),
        DeclareLaunchArgument(
            'pcd_file',
            default_value='auto',
            description='Full path or name of .pcd 3D map file (auto = derives <map_stem>.pcd)'
        ),
        DeclareLaunchArgument(
            'use_octomap',
            default_value='false',
            description='Whether to launch OctoMap 3D visualization alongside navigation'
        ),
        DeclareLaunchArgument(
            'octomap_file',
            default_value='/home/gyrotronics/amr_ws/maps/my_octomap.bt',
            description='Full path to .bt OctoMap file to load for 3D navigation display'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true'
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Automatically startup the nav2 stack'
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(pkg_amr_navigation, 'config', 'nav2_params.yaml'),
            description='Full path to Nav2 parameters file'
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Launch RViz2 for navigation goal setting'
        ),
        OpaqueFunction(function=_launch_navigation_nodes)
    ])
