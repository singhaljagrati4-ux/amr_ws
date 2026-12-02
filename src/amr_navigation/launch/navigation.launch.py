import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')
    pkg_amr_navigation = get_package_share_directory('amr_navigation')

    # Resolve BT XML path portably at launch time (avoids hardcoded absolute paths in YAML)
    bt_xml_path = os.path.join(pkg_amr_navigation, 'behavior_trees', 'navigate_to_pose_smooth.xml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('params_file')
    use_composition = LaunchConfiguration('use_composition')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock if true'
    )

    declare_autostart = DeclareLaunchArgument(
        'autostart',
        default_value='true',
        description='Automatically startup the nav2 stack'
    )

    declare_params_file = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(pkg_amr_navigation, 'config', 'nav2_params.yaml'),
        description='Full path to Nav2 configuration parameters file'
    )

    declare_use_composition = DeclareLaunchArgument(
        'use_composition',
        default_value='False',
        description='Whether to use composable nodes'
    )

    # NOTE: PointCloud→LaserScan converter is intentionally NOT launched here.
    # It is started by robot_base.launch.py inside setup_livox() to avoid
    # duplicate pointcloud_to_laserscan_node instances publishing to /scan.

    # Nav2 Core Navigation Stack
    nav2_navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'params_file': params_file,
            'use_composition': use_composition,
            'default_nav_to_pose_bt_xml': bt_xml_path,  # Override hardcoded path in YAML
        }.items()
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_autostart,
        declare_params_file,
        declare_use_composition,
        nav2_navigation
    ])
