import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')
    pkg_amr_navigation = get_package_share_directory('amr_navigation')
    pkg_bringup = get_package_share_directory('amr_bringup')

    map_yaml_file = LaunchConfiguration('map')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('params_file')
    use_rviz = LaunchConfiguration('rviz')
    load_map = LaunchConfiguration('load_map')

    declare_load_map_cmd = DeclareLaunchArgument(
        'load_map',
        default_value='false',
        description='Whether to load map and AMCL internally. Set false to open map separately in another terminal.'
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        'map',
        default_value='/home/gyrotronics/amr_ws/maps/my_map.yaml',
        description='Full path to 2D map yaml file to load (only used if load_map:=true)'
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock if true'
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        'autostart',
        default_value='true',
        description='Automatically startup the nav2 stack'
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(pkg_amr_navigation, 'config', 'nav2_params.yaml'),
        description='Full path to Nav2 parameters file'
    )

    declare_use_rviz_cmd = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Launch RViz2 for navigation goal setting'
    )

    # 1A. Pure Navigation Stack (No map server loaded; waits for map opened from another terminal)
    nav2_navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'params_file': params_file,
            'use_composition': 'False',
            'use_respawn': 'False'
        }.items(),
        condition=UnlessCondition(load_map)
    )

    # 1B. Combined Bringup (Localization + Navigation) if user explicitly specifies load_map:=true
    nav2_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'map': map_yaml_file,
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'params_file': params_file,
            'use_composition': 'False',
            'use_respawn': 'False'
        }.items(),
        condition=IfCondition(load_map)
    )

    # 2. RViz2 configured for Goal Setting and Costmap tracking
    rviz_config_path = os.path.join(pkg_bringup, 'rviz', 'amr_system.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_navigation',
        arguments=['-d', rviz_config_path],
        condition=IfCondition(use_rviz),
        output='screen'
    )

    return LaunchDescription([
        declare_load_map_cmd,
        declare_map_yaml_cmd,
        declare_use_sim_time_cmd,
        declare_autostart_cmd,
        declare_params_file_cmd,
        declare_use_rviz_cmd,
        nav2_navigation_launch,
        nav2_bringup_launch,
        rviz_node
    ])
