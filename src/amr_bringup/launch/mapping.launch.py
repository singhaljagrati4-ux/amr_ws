import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def setup_mapping(context, *args, **kwargs):
    mapping_mode = context.launch_configurations.get('mapping_mode', '3d').strip().lower()
    use_sim_time_val = context.launch_configurations.get('use_sim_time', 'false').lower() in ('true', '1')
    use_rviz_val = context.launch_configurations.get('rviz', 'true').lower() in ('true', '1')
    use_octomap_val = context.launch_configurations.get('use_octomap', 'false').lower() in ('true', '1')
    publish_robot_state_val = context.launch_configurations.get('publish_robot_state', 'false').lower() in ('true', '1')
    map_file_path = context.launch_configurations.get(
        'map_file_path',
        os.path.expanduser('~/amr_ws/maps/my_pointcloud_map.pcd')
    )

    pkg_bringup = get_package_share_directory('amr_bringup')
    pkg_fast_lio = get_package_share_directory('fast_lio')

    entities = []

    # Optional: Robot State Publisher (publishes URDF & robot transforms if robot_base is not running)
    if publish_robot_state_val:
        import xacro
        pkg_description = get_package_share_directory('amr_description')
        xacro_file = os.path.join(pkg_description, 'urdf', 'amr.urdf.xacro')
        robot_description_config = xacro.process_file(xacro_file)
        robot_description = {'robot_description': robot_description_config.toxml()}
        robot_state_publisher_node = Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[robot_description, {'use_sim_time': use_sim_time_val}]
        )
        entities.append(robot_state_publisher_node)

    # ---------------------------------------------------------
    # 3D Mapping Mode: FAST-LIO2 LiDAR-Inertial SLAM (Default)
    # ---------------------------------------------------------
    if mapping_mode in ('3d', 'fast_lio', 'fastlio', 'pointcloud'):
        config_path = context.launch_configurations.get(
            'config_path',
            os.path.join(pkg_fast_lio, 'config')
        )
        config_file = context.launch_configurations.get('config_file', 'mid360.yaml')
        config_full_path = os.path.join(config_path, config_file)

        # 1. FAST-LIO2 Node (builds 3D Point Cloud map from Livox Mid-360)
        body_yaw_offset_str = context.launch_configurations.get('body_yaw_offset', '0.0').strip()
        body_yaw_offset_val = float(body_yaw_offset_str) if body_yaw_offset_str else 0.0

        mount_yaw_offset_str = context.launch_configurations.get('mount_yaw_offset', '-1.5707963').strip()
        mount_yaw_offset_val = float(mount_yaw_offset_str) if mount_yaw_offset_str else -1.5707963

        fast_lio_node = Node(
            package='fast_lio',
            executable='fastlio_mapping',
            name='fastlio_mapping',
            output='screen',
            parameters=[
                config_full_path,
                {
                    'use_sim_time': use_sim_time_val,
                    'map_file_path': map_file_path,
                    'pcd_save.pcd_save_en': True,
                    'publish.body_yaw_offset': body_yaw_offset_val,
                    'mapping.mount_yaw_offset': mount_yaw_offset_val
                }
            ]
        )
        entities.append(fast_lio_node)

        # 2. RViz2 3D Point Cloud Viewer
        if use_rviz_val:
            rviz_cfg = context.launch_configurations.get(
                'rviz_cfg',
                os.path.join(pkg_fast_lio, 'rviz', 'fastlio.rviz')
            )
            rviz_node = Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2_fastlio',
                arguments=['-d', rviz_cfg],
                output='screen'
            )
            entities.append(rviz_node)

        # 3. Optional: OctoMap 3D Voxel Grid Server
        if use_octomap_val:
            octomap_params = os.path.join(pkg_bringup, 'config', 'octomap_params.yaml')
            octomap_node = Node(
                package='octomap_server',
                executable='octomap_server_node',
                name='octomap_server',
                output='screen',
                parameters=[octomap_params, {'use_sim_time': use_sim_time_val}],
                remappings=[
                    ('cloud_in', '/cloud_registered')
                ]
            )
            entities.append(octomap_node)

    # ---------------------------------------------------------
    # 2D Mapping Mode: SLAM Toolbox (Fallback / Option)
    # ---------------------------------------------------------
    else:
        slam_params_file = context.launch_configurations.get(
            'slam_params_file',
            os.path.join(pkg_bringup, 'config', 'amr_slam_toolbox.yaml')
        )

        slam_toolbox_node = LifecycleNode(
            parameters=[
                slam_params_file,
                {
                    'use_lifecycle_manager': False,
                    'use_sim_time': use_sim_time_val,
                    'odom_frame': 'odom',
                    'map_frame': 'map',
                    'base_frame': 'base_footprint',
                    'scan_topic': '/scan'
                }
            ],
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            namespace=''
        )
        entities.append(slam_toolbox_node)

        autostart_val = context.launch_configurations.get('autostart', 'true').lower() in ('true', '1')
        if autostart_val:
            entities.append(
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(slam_toolbox_node),
                        transition_id=Transition.TRANSITION_CONFIGURE
                    )
                )
            )
            entities.append(
                RegisterEventHandler(
                    OnStateTransition(
                        target_lifecycle_node=slam_toolbox_node,
                        start_state='configuring',
                        goal_state='inactive',
                        entities=[
                            LogInfo(msg='[Mapping] Slam Toolbox is activating...'),
                            EmitEvent(event=ChangeState(
                                lifecycle_node_matcher=matches_action(slam_toolbox_node),
                                transition_id=Transition.TRANSITION_ACTIVATE
                            ))
                        ]
                    )
                )
            )

        if use_rviz_val:
            rviz_config_path = os.path.join(pkg_bringup, 'rviz', 'amr_system.rviz')
            rviz_node = Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2_mapping',
                arguments=['-d', rviz_config_path],
                output='screen'
            )
            entities.append(rviz_node)

    return entities


def generate_launch_description():
    pkg_bringup = get_package_share_directory('amr_bringup')
    pkg_fast_lio = get_package_share_directory('fast_lio')

    default_config_path = os.path.join(pkg_fast_lio, 'config')
    default_rviz_cfg = os.path.join(pkg_fast_lio, 'rviz', 'fastlio.rviz')
    default_map_path = os.path.expanduser('~/amr_ws/maps/my_pointcloud_map.pcd')
    default_slam_params = os.path.join(pkg_bringup, 'config', 'amr_slam_toolbox.yaml')

    return LaunchDescription([
        # Mapping Mode: '3d' (FAST-LIO2 Point Cloud, Default) or '2d' (SLAM Toolbox)
        DeclareLaunchArgument(
            'mapping_mode',
            default_value='3d',
            description="Mapping mode: '3d' for FAST-LIO2 3D Point Cloud (default) or '2d' for SLAM Toolbox"
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true'
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Launch RViz for monitoring map generation (set false for headless or Web GUI)'
        ),
        DeclareLaunchArgument(
            'config_path',
            default_value=default_config_path,
            description='Directory containing FAST-LIO config YAML'
        ),
        DeclareLaunchArgument(
            'config_file',
            default_value='mid360.yaml',
            description='FAST-LIO config file name (e.g. mid360.yaml)'
        ),
        DeclareLaunchArgument(
            'rviz_cfg',
            default_value=default_rviz_cfg,
            description='RViz configuration file path for 3D mapping'
        ),
        DeclareLaunchArgument(
            'map_file_path',
            default_value=default_map_path,
            description='Destination path to save the 3D point cloud map (.pcd)'
        ),
        DeclareLaunchArgument(
            'use_octomap',
            default_value='false',
            description='Launch OctoMap 3D voxel server alongside FAST-LIO'
        ),
        DeclareLaunchArgument(
            'body_yaw_offset',
            default_value='0.0',
            description='Yaw orientation offset in radians for FAST-LIO robot pose (default: 0.0)'
        ),
        DeclareLaunchArgument(
            'mount_yaw_offset',
            default_value='-1.5707963',
            description='Physical mounting yaw offset in radians for LiDAR and IMU (default: -1.5707963 for Livox Mid-360 mounted turned 90 deg right)'
        ),
        DeclareLaunchArgument(
            'publish_robot_state',
            default_value='false',
            description='Launch robot_state_publisher to broadcast robot model and TFs (set true if robot_base is not already running)'
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Automatically startup slam_toolbox lifecycle (for 2D mode)'
        ),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=default_slam_params,
            description='Full path to slam_toolbox configuration YAML (for 2D mode)'
        ),

        OpaqueFunction(function=setup_mapping)
    ])
