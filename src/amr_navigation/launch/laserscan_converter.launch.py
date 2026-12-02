import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    target_frame = LaunchConfiguration('target_frame')
    input_cloud = LaunchConfiguration('input_cloud')

    declare_target_frame = DeclareLaunchArgument(
        'target_frame',
        default_value='base_footprint',
        description='Target frame for 2D scan output'
    )

    declare_input_cloud = DeclareLaunchArgument(
        'input_cloud',
        default_value='/cloud_registered',
        description='Input PointCloud2 topic from FAST-LIO'
    )

    # Convert 3D LiDAR point cloud (or FAST-LIO registered cloud) to 2D LaserScan
    pointcloud_to_laserscan_node = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        output='screen',
        remappings=[
            ('cloud_in', input_cloud),
            ('scan', '/scan')
        ],
        parameters=[{
            'target_frame': target_frame,
            'transform_tolerance': 0.2,
            'min_height': 0.15,
            'max_height': 0.85,
            'angle_min': -3.14159,
            'angle_max': 3.14159,
            'angle_increment': 0.0087, # ~0.5 deg
            'scan_time': 0.1,          # 10 Hz
            'range_min': 0.28,         # Outside 0.262 m footprint corner radius so chassis/antennas are never hit
            'range_max': 20.0,
            'use_inf': False,
            'inf_epsilon': 1.0,
            'qos_overrides./scan.publisher.reliability': 'reliable'
        }]
    )

    return LaunchDescription([
        declare_target_frame,
        declare_input_cloud,
        pointcloud_to_laserscan_node
    ])
