import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_web_gui = get_package_share_directory('amr_web_gui')
    default_config = os.path.join(pkg_web_gui, 'config', 'config.json')

    host_arg = DeclareLaunchArgument(
        'host', default_value='0.0.0.0',
        description='Host IP interface to bind Flask (default: 0.0.0.0 for all interfaces)'
    )
    port_arg = DeclareLaunchArgument(
        'port', default_value='5000',
        description='Web server port (default: 5000)'
    )
    config_arg = DeclareLaunchArgument(
        'config', default_value=default_config,
        description='Path to web GUI configuration JSON'
    )

    web_gui_node = Node(
        package='amr_web_gui',
        executable='web_gui_node',
        name='amr_web_gui_server',
        output='screen',
        arguments=[
            '--host', LaunchConfiguration('host'),
            '--port', LaunchConfiguration('port'),
            '--config', LaunchConfiguration('config')
        ]
    )

    return LaunchDescription([
        host_arg,
        port_arg,
        config_arg,
        web_gui_node
    ])
