import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    # Package directories
    pkg_description = get_package_share_directory('amr_description')
    pkg_hardware = get_package_share_directory('amr_hardware')
    pkg_witmotion = get_package_share_directory('witmotion_ros2')
    pkg_fast_lio = get_package_share_directory('fast_lio')
    pkg_localization = get_package_share_directory('amr_localization')
    pkg_navigation = get_package_share_directory('amr_navigation')
    pkg_bringup = get_package_share_directory('amr_bringup')
    pkg_realsense = get_package_share_directory('realsense2_camera')

    # Launch configurations
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_hardware = LaunchConfiguration('use_hardware')
    use_witmotion = LaunchConfiguration('use_witmotion')
    use_gps = LaunchConfiguration('use_gps')
    use_camera = LaunchConfiguration('use_camera')
    use_fast_lio = LaunchConfiguration('use_fast_lio')
    use_nav2 = LaunchConfiguration('use_nav2')
    use_localization = LaunchConfiguration('use_localization')
    use_rviz = LaunchConfiguration('rviz')

    # Declare arguments
    declare_use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='false', description='Use sim time')
    declare_use_hardware = DeclareLaunchArgument('use_hardware', default_value='true', description='Launch motor & wheel odometry')
    declare_use_witmotion = DeclareLaunchArgument('use_witmotion', default_value='true', description='Launch Witmotion IMU driver')
    declare_use_gps = DeclareLaunchArgument('use_gps', default_value='true', description='Launch GPS driver')
    declare_use_camera = DeclareLaunchArgument('use_camera', default_value='true', description='Launch RealSense D455/D435 Camera')
    declare_use_fast_lio = DeclareLaunchArgument('use_fast_lio', default_value='true', description='Launch FAST-LIO2 SLAM')
    declare_use_nav2 = DeclareLaunchArgument('use_nav2', default_value='true', description='Launch Nav2 navigation stack')
    declare_use_localization = DeclareLaunchArgument('use_localization', default_value='false', description='Launch dual EKF and NavSat sensor fusion (set true for GPS outdoor use)')
    declare_use_rviz = DeclareLaunchArgument('rviz', default_value='true', description='Launch RViz2')

    # 1. URDF Robot State Publisher & Static Joints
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

    # 2. Hardware: Arduino Motor Bridge & Wheel Odometry (publish_tf=false when EKF is active)
    hardware_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_hardware, 'launch', 'hardware.launch.py')
        ),
        launch_arguments={'publish_tf': 'false'}.items(),
        condition=IfCondition(use_hardware)
    )

    # 3. Witmotion IMU Driver
    witmotion_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_witmotion, 'launch', 'witmotion.launch.py')
        ),
        condition=IfCondition(use_witmotion)
    )

    # 4. GPS Driver (nmea_serial_driver)
    gps_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_localization, 'launch', 'gps.launch.py')
        ),
        condition=IfCondition(use_gps)
    )

    # 5. RealSense Camera Driver (RGB-D + PointCloud)
    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_realsense, 'launch', 'rs_launch.py')
        ),
        launch_arguments={
            'camera_name': 'camera',
            'camera_namespace': 'camera',
            'rgb_camera.profile': '640x480x15',
            'enable_color': 'true',
            'enable_depth': 'false',
            'align_depth.enable': 'false',
            'pointcloud.enable': 'false',
        }.items(),
        condition=IfCondition(use_camera)
    )

    # 6. FAST-LIO2 Mapping (LiDAR-Inertial SLAM)
    fast_lio_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_fast_lio, 'launch', 'mapping.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'rviz': 'false' # Managed centrally
        }.items(),
        condition=IfCondition(use_fast_lio)
    )

    # 7. Localization: Dual EKF (odom + map) & NavSat Transform
    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_localization, 'launch', 'localization.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(use_localization)
    )

    # 8. Navigation: Nav2 Stack + PointCloud-to-LaserScan Converter
    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_navigation, 'launch', 'navigation.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'autostart': 'true'
        }.items(),
        condition=IfCondition(use_nav2)
    )

    # 9. RViz2 Visualization
    rviz_config_path = os.path.join(pkg_bringup, 'rviz', 'amr_system.rviz')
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
        declare_use_witmotion,
        declare_use_gps,
        declare_use_camera,
        declare_use_fast_lio,
        declare_use_nav2,
        declare_use_localization,
        declare_use_rviz,
        robot_state_publisher_node,
        joint_state_publisher_node,
        hardware_launch,
        witmotion_launch,
        gps_launch,
        camera_launch,
        fast_lio_launch,
        localization_launch,
        navigation_launch,
        rviz_node
    ])
