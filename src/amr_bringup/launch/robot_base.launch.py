import os
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    pkg_description = get_package_share_directory('amr_description')
    pkg_hardware = get_package_share_directory('amr_hardware')
    pkg_witmotion = get_package_share_directory('witmotion_ros2')
    pkg_localization = get_package_share_directory('amr_localization')
    pkg_fast_lio = get_package_share_directory('fast_lio')
    pkg_navigation = get_package_share_directory('amr_navigation')
    pkg_bringup = get_package_share_directory('amr_bringup')
    pkg_realsense = get_package_share_directory('realsense2_camera')
    pkg_livox = get_package_share_directory('livox_ros_driver2')

    # Launch Configurations
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_hardware = LaunchConfiguration('use_hardware')
    serial_port = LaunchConfiguration('serial_port')
    baudrate = LaunchConfiguration('baudrate')
    publish_tf = LaunchConfiguration('publish_tf')
    wheel_radius = LaunchConfiguration('wheel_radius')
    track_width = LaunchConfiguration('track_width')
    skid_factor = LaunchConfiguration('skid_factor')
    use_witmotion = LaunchConfiguration('use_witmotion')
    use_livox = LaunchConfiguration('use_livox')
    use_gps = LaunchConfiguration('use_gps')
    use_camera = LaunchConfiguration('use_camera')
    use_fast_lio = LaunchConfiguration('use_fast_lio')
    use_localization = LaunchConfiguration('use_localization')
    use_rviz = LaunchConfiguration('rviz')

    # Declare Arguments
    declare_use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='false', description='Use sim time')
    declare_use_hardware = DeclareLaunchArgument('use_hardware', default_value='true', description='Launch motor & wheel odometry')
    declare_serial_port = DeclareLaunchArgument('serial_port', default_value='/dev/arduino', description='Serial port for Arduino controller')
    declare_baudrate = DeclareLaunchArgument('baudrate', default_value='115200', description='Baudrate for Arduino controller')
    declare_publish_tf = DeclareLaunchArgument('publish_tf', default_value='auto', description='Publish TF from wheel odometry (auto, true, or false)')
    declare_wheel_radius = DeclareLaunchArgument('wheel_radius', default_value='0.07547', description='Calibrated rolling wheel radius in meters')
    declare_track_width = DeclareLaunchArgument('track_width', default_value='0.30', description='Physical track width in meters (30 cm)')
    declare_skid_factor = DeclareLaunchArgument('skid_factor', default_value='2.80', description='Calibrated skid-steer scrub multiplier: doubled because robot was turning 50% of expected angle')
    declare_use_witmotion = DeclareLaunchArgument('use_witmotion', default_value='true', description='Launch Witmotion IMU driver')
    declare_use_livox = DeclareLaunchArgument('use_livox', default_value='true', description='Launch Livox Mid-360 LiDAR driver')
    declare_xfer_format = DeclareLaunchArgument('xfer_format', default_value='auto', description='Livox transfer format: auto (0 for Nav2, 1 if use_fast_lio), 0 (PointCloud2 for Navigation & 2D SLAM), 1 (CustomMsg for FAST-LIO 3D SLAM)')
    declare_use_gps = DeclareLaunchArgument('use_gps', default_value='false', description='Launch GPS driver (default false for indoor use; set true outdoor)')
    declare_use_camera = DeclareLaunchArgument('use_camera', default_value='true', description='Launch RealSense Camera')
    declare_use_fast_lio = DeclareLaunchArgument('use_fast_lio', default_value='false', description='Launch FAST-LIO2 SLAM odometry')
    declare_use_localization = DeclareLaunchArgument('use_localization', default_value='false', description='Launch dual EKF and NavSat sensor fusion')
    declare_use_rviz = DeclareLaunchArgument('rviz', default_value='false', description='Launch RViz2 (default false to prevent duplicate RViz with navigation)')

    # 1. URDF Robot State Publisher & Joint State Publisher
    xacro_file = os.path.join(pkg_description, 'urdf', 'amr.urdf.xacro')
    robot_description_config = xacro.process_file(xacro_file)
    robot_description = {'robot_description': robot_description_config.toxml()}

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {'use_sim_time': use_sim_time}]
    )

    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=UnlessCondition(use_hardware)
    )

    # 2. Hardware: Arduino Motor Bridge & Wheel Odometry (Auto-resolves TF conflict if EKF/FAST-LIO is active)
    def setup_hardware(context, *args, **kwargs):
        use_hardware_val = context.launch_configurations.get('use_hardware', 'true').lower() in ('true', '1')
        if not use_hardware_val:
            return []

        use_loc_val = context.launch_configurations.get('use_localization', 'false').lower() in ('true', '1')
        use_fast_val = context.launch_configurations.get('use_fast_lio', 'false').lower() in ('true', '1')
        user_pub_tf = context.launch_configurations.get('publish_tf', 'auto').lower()

        if user_pub_tf == 'auto':
            # Disable wheel odometry TF if localization (EKF) or FAST-LIO publishes odom -> base_footprint TF
            effective_pub_tf = 'false' if (use_loc_val or use_fast_val) else 'true'
        else:
            effective_pub_tf = user_pub_tf

        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_hardware, 'launch', 'hardware.launch.py')),
                launch_arguments={
                    'serial_port': serial_port,
                    'baudrate': baudrate,
                    'publish_tf': effective_pub_tf,
                    'wheel_radius': wheel_radius,
                    'track_width': track_width,
                    'skid_factor': skid_factor
                }.items()
            )
        ]

    hardware_opaque = OpaqueFunction(function=setup_hardware)

    # 3. Witmotion IMU Driver
    witmotion_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_witmotion, 'launch', 'witmotion.launch.py')),
        condition=IfCondition(use_witmotion)
    )

    # 4. Livox Mid-360 Driver & LaserScan Converter
    def setup_livox(context, *args, **kwargs):
        use_livox_val = context.launch_configurations.get('use_livox', 'false').lower() in ('true', '1')
        if not use_livox_val:
            return []

        use_fast_lio_val = context.launch_configurations.get('use_fast_lio', 'false').lower() in ('true', '1')
        xfer_format_str = context.launch_configurations.get('xfer_format', 'auto').strip()
        # Format: 0 = PointCloud2 (for Nav2 & 2D SLAM), 1 = CustomMsg (for FAST-LIO 3D SLAM)
        if xfer_format_str == 'auto':
            xfer_format = 1
        else:
            xfer_format = int(xfer_format_str)
        user_config_path = os.path.join(pkg_livox, 'config', 'MID360_config.json')

        livox_driver = Node(
            package='livox_ros_driver2',
            executable='livox_ros_driver2_node',
            name='livox_lidar_publisher',
            output='screen',
            parameters=[{
                'xfer_format': xfer_format,
                'multi_topic': 0,
                'data_src': 0,
                'publish_freq': 10.0,
                'output_data_type': 0,
                'frame_id': 'livox_frame',
                'user_config_path': user_config_path,
                'cmdline_input_bd_code': 'livox0000000001'
            }]
        )

        livox_pc2_converter = Node(
            package='fast_lio',
            executable='livox_to_pc2_node',
            name='livox_to_pointcloud2',
            output='screen',
            parameters=[{
                'input_topic': '/livox/lidar',
                'output_topic': '/livox/lidar_pc2',
                'target_frame': 'livox_frame'
            }]
        )

        # Convert PointCloud2 to 2D LaserScan: uses /livox/lidar_pc2 so /scan is always active for AMCL & Nav2
        laserscan_converter = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_navigation, 'launch', 'laserscan_converter.launch.py')),
            launch_arguments={
                'target_frame': 'base_footprint',
                'input_cloud': '/livox/lidar_pc2'
            }.items()
        )

        return [livox_driver, livox_pc2_converter, laserscan_converter]

    livox_opaque = OpaqueFunction(function=setup_livox)

    # 5. GPS Driver (nmea_serial_driver)
    gps_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_localization, 'launch', 'gps.launch.py')),
        condition=IfCondition(use_gps)
    )

    # 6. RealSense Camera Driver (RGB stream for live visualization only; depth/infra/pointcloud disabled)
    camera_node = Node(
        package='realsense2_camera',
        namespace='camera',
        name='camera',
        executable='realsense2_camera_node',
        parameters=[{
            'enable_color': True,
            'rgb_camera.color_profile': '640x480x15',
            'enable_depth': False,
            'enable_infra': False,
            'enable_infra1': False,
            'enable_infra2': False,
            'pointcloud.enable': False,
            'align_depth.enable': False,
        }],
        output='screen',
        condition=IfCondition(use_camera)
    )

    # 7. FAST-LIO2 Odometry and Mapping
    fast_lio_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_fast_lio, 'launch', 'mapping.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time, 'rviz': 'false'}.items(),
        condition=IfCondition(use_fast_lio)
    )

    # 8. Sensor Fusion Localization (Dual EKF + NavSat)
    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_localization, 'launch', 'localization.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(use_localization)
    )

    # 9. PointCloud to LaserScan converter handled inside setup_livox above

    # 10. RViz2 Visualization
    rviz_config_path = os.path.join(pkg_bringup, 'rviz', 'amr_base.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_path],
        condition=IfCondition(use_rviz),
        output='screen'
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_use_hardware,
        declare_serial_port,
        declare_baudrate,
        declare_publish_tf,
        declare_wheel_radius,
        declare_track_width,
        declare_skid_factor,
        declare_use_witmotion,
        declare_use_livox,
        declare_xfer_format,
        declare_use_gps,
        declare_use_camera,
        declare_use_fast_lio,
        declare_use_localization,
        declare_use_rviz,
        robot_state_publisher_node,
        joint_state_publisher_node,
        hardware_opaque,
        witmotion_launch,
        livox_opaque,
        gps_launch,
        camera_node,
        fast_lio_launch,
        localization_launch,
        rviz_node
    ])
