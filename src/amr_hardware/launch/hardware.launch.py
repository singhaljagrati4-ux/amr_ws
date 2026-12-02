import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    serial_port = LaunchConfiguration('serial_port')
    baudrate = LaunchConfiguration('baudrate')
    publish_tf = LaunchConfiguration('publish_tf')
    wheel_radius = LaunchConfiguration('wheel_radius')
    track_width = LaunchConfiguration('track_width')
    skid_factor = LaunchConfiguration('skid_factor')

    declare_serial_port = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/arduino',
        description='Serial port for Arduino motor controller'
    )

    declare_baudrate = DeclareLaunchArgument(
        'baudrate',
        default_value='115200',
        description='Baudrate for Arduino motor controller'
    )

    declare_publish_tf = DeclareLaunchArgument(
        'publish_tf',
        default_value='false',
        description='Publish TF from wheel odometry (false if EKF is used)'
    )

    declare_wheel_radius = DeclareLaunchArgument(
        'wheel_radius',
        default_value='0.07547',
        description='Calibrated rolling wheel radius in meters (75.47mm)'
    )

    declare_track_width = DeclareLaunchArgument(
        'track_width',
        default_value='0.30',
        description='Physical track width in meters (30 cm)'
    )

    declare_skid_factor = DeclareLaunchArgument(
        'skid_factor',
        default_value='2.80',
        description='Calibrated skid-steer scrub multiplier for exact turning angles'
    )

    declare_steps_per_rev = DeclareLaunchArgument(
        'steps_per_rev',
        default_value='800',
        description='Steps per revolution for stepper drivers (800 steps/rev)'
    )

    motor_bridge_node = Node(
        package='amr_hardware',
        executable='motor_bridge_node.py',
        name='arduino_serial_bridge',
        output='screen',
        parameters=[{
            'port': serial_port,
            'baudrate': baudrate,
            'wheel_radius': wheel_radius,
            'track_width': track_width,
            'skid_factor': skid_factor,
            'steps_per_rev': LaunchConfiguration('steps_per_rev')
        }]
    )

    wheel_odometry_node = Node(
        package='amr_hardware',
        executable='wheel_odometry_node.py',
        name='wheel_odometry_node',
        output='screen',
        parameters=[{
            'wheel_radius': wheel_radius,
            'track_width': track_width,
            'publish_tf': publish_tf,
            'velocity_topic': '/actual_vel'  # Use actual Arduino velocity, not raw cmd_vel
        }]
    )

    return LaunchDescription([
        declare_serial_port,
        declare_baudrate,
        declare_publish_tf,
        declare_wheel_radius,
        declare_track_width,
        declare_skid_factor,
        declare_steps_per_rev,
        motor_bridge_node,
        wheel_odometry_node
    ])
