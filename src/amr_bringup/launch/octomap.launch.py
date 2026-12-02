import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_bringup = get_package_share_directory('amr_bringup')
    default_config_path = os.path.join(pkg_bringup, 'config', 'octomap_params.yaml')
    default_rviz_config = os.path.join(pkg_bringup, 'rviz', 'octomap.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    pointcloud_topic = LaunchConfiguration('pointcloud_topic')
    use_rviz = LaunchConfiguration('rviz')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock if true'
    )

    declare_params_file = DeclareLaunchArgument(
        'params_file',
        default_value=default_config_path,
        description='Full path to octomap parameters YAML file'
    )

    declare_pointcloud_topic = DeclareLaunchArgument(
        'pointcloud_topic',
        default_value='/cloud_registered',
        description='Input PointCloud2 topic (e.g. /cloud_registered from FAST-LIO or /camera/camera/depth/color/points)'
    )

    declare_use_rviz = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Launch RViz2 for 3D OctoMap visual monitoring'
    )

    octomap_server_node = Node(
        package='octomap_server',
        executable='octomap_server_node',
        name='octomap_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=[
            ('cloud_in', pointcloud_topic)
        ]
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_octomap',
        arguments=['-d', default_rviz_config],
        condition=IfCondition(use_rviz),
        output='screen'
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_params_file,
        declare_pointcloud_topic,
        declare_use_rviz,
        octomap_server_node,
        rviz_node
    ])
