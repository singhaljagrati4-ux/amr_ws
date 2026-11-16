import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_localization = get_package_share_directory('amr_localization')
    default_config_path = os.path.join(pkg_localization, 'config', 'gps_driver.yaml')

    port = LaunchConfiguration('port')
    baud = LaunchConfiguration('baud')
    config_file = LaunchConfiguration('config_file')

    declare_port = DeclareLaunchArgument(
        'port',
        default_value='/dev/gps',
        description='Serial port for GPS device'
    )

    declare_baud = DeclareLaunchArgument(
        'baud',
        default_value='9600',
        description='Baud rate for GPS device'
    )

    declare_config_file = DeclareLaunchArgument(
        'config_file',
        default_value=default_config_path,
        description='Path to GPS driver yaml configuration'
    )

    gps_node = Node(
        package='nmea_navsat_driver',
        executable='nmea_serial_driver',
        name='nmea_serial_driver',
        output='screen',
        parameters=[
            config_file,
            {
                'port': port,
                'baud': baud,
                'frame_id': 'gps_link'
            }
        ],
        remappings=[
            ('fix', '/fix'),
            ('vel', '/gps/vel')
        ]
    )

    return LaunchDescription([
        declare_port,
        declare_baud,
        declare_config_file,
        gps_node
    ])
