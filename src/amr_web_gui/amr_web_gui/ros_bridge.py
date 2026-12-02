import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rclpy.action import ActionClient
from rclpy.action.client import ClientGoalHandle

from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from nav2_msgs.action import NavigateToPose
from sensor_msgs.msg import Image, NavSatFix, LaserScan, PointCloud2
from std_msgs.msg import String, Bool
from std_srvs.srv import Empty
from action_msgs.msg import GoalStatus
from rcl_interfaces.msg import Log
from tf2_ros import Buffer, TransformListener
import sensor_msgs_py.point_cloud2 as pc2
import json
import os
import sys

import math
import time
import base64
import threading
import numpy as np
import cv2
from cv_bridge import CvBridge

def quaternion_to_yaw(x, y, z, w):
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)

def yaw_to_quaternion(yaw):
    return {
        'x': 0.0,
        'y': 0.0,
        'z': math.sin(yaw / 2.0),
        'w': math.cos(yaw / 2.0)
    }

class RosBridge(Node):
    def __init__(self, config, process_manager=None):
        super().__init__('amr_web_gui_node')
        self.config = config
        self.process_manager = process_manager
        self.bridge = CvBridge()
        self.lock = threading.Lock()

        # Telemetry State
        self.telemetry = {
            'odom_x': 0.0,
            'odom_y': 0.0,
            'odom_yaw': 0.0,
            'linear_vel': 0.0,
            'angular_vel': 0.0,
            'map_x': 0.0,
            'map_y': 0.0,
            'map_yaw': 0.0,
            'has_amcl_pose': False,
            'gps_lat': None,
            'gps_lon': None,
            'gps_alt': None,
            'gps_status': -1,
            'last_odom_time': 0,
            'last_map_time': 0,
            'last_camera_time': 0,
            'teensy_em': 0,
            'teensy_alm1': 0,
            'teensy_alm2': 0,
            'teensy_alm3': 0,
            'teensy_alm4': 0,
            'hardware_fault': False,
            'active_alarms': [],
            'emergency_stop': False,
            'hw_emergency_stop': False,
            'gui_emergency_stop': False,
            'driving_enabled': True,
            'last_teensy_time': 0,
            'alarm_cancelled_mission': False
        }

        self.gui_estop_active = False

        # Track previous fault state for alarm-triggered mission cancellation
        self._prev_hardware_fault = False

        # Map State
        self.map_data = {
            'has_map': False,
            'width': 0,
            'height': 0,
            'resolution': 0.05,
            'origin_x': 0.0,
            'origin_y': 0.0,
            'png_base64': None,
            'timestamp': 0
        }
        self.map_grid = None
        self.map_grid_info = None

        # Global & Local Costmaps (for Initial Pose alignment & navigation monitoring)
        self.global_costmap = {
            'has_costmap': False,
            'width': 0,
            'height': 0,
            'resolution': 0.05,
            'origin_x': 0.0,
            'origin_y': 0.0,
            'png_base64': None,
            'timestamp': 0
        }
        self.map_grid = None
        self.map_grid_info = None
        self.local_costmap = {
            'has_costmap': False,
            'width': 0,
            'height': 0,
            'resolution': 0.05,
            'origin_x': 0.0,
            'origin_y': 0.0,
            'png_base64': None,
            'timestamp': 0
        }
        self.map_grid = None
        self.map_grid_info = None

        # Path State
        self.planned_path = []

        # Laser Scan (for 2D visualization & map-synchronized 3D overlay)
        self.latest_scan_points = []
        self.latest_scan_world_points = []
        self.scan_world_frame_id = ""
        self.last_scan_time = 0.0

        # 3D Dense Point Cloud Vision (from LiDAR / FAST-LIO: /cloud_registered & /livox/lidar)
        self.latest_cloud_points = []
        self.cloud_frame_id = ""
        self.last_cloud_time = 0.0
        self.last_cloud_requested_time = 0.0

        # 3D SLAM Map (from FAST-LIO /Laser_map & OctoMap)
        self.latest_laser_map_points = []
        self.laser_map_frame_id = "camera_init"
        self.last_laser_map_time = 0.0
        self.last_registered_cloud_time = 0.0
        self.last_fastlio_odom_time = 0.0
        self._last_tf_pose_time = 0.0

        # Video State
        self.latest_jpeg = None
        self._cached_placeholder = None
        self._generate_placeholder_frame("Waiting for camera stream...")

        # Watchdog for teleoperation
        self.last_cmd_vel_time = 0.0
        self.target_linear = 0.0
        self.target_angular = 0.0
        self.timeout_sec = float(self.config.get('cmd_vel_timeout_sec', 1.0))

        # Waypoint Queue State
        # Each waypoint: {'x': float, 'y': float, 'yaw': float, 'label': str}
        self.waypoint_queue = []          # Full ordered list (read-only snapshot)
        self._wp_pending = []             # Internal mutable queue being executed
        self._wp_index = 0                # Index of current waypoint being navigated
        self._wp_total = 0                # Total waypoints in the current mission
        self._wp_status = 'idle'          # 'idle' | 'running' | 'paused' | 'succeeded' | 'failed' | 'cancelled'
        self._wp_loop_mode = 'none'       # 'none' | 'count' | 'infinite'
        self._wp_loop_count = 1           # Target loops
        self._wp_current_loop = 1         # Current cycle
        self._wp_dwell_time = 0.0         # Hold duration in seconds
        self._wp_is_holding = False       # True while pausing at a waypoint
        self._wp_hold_remaining = 0.0     # Countdown in seconds
        self._wp_current_goal: ClientGoalHandle | None = None
        self._nav_action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._wp_thread: threading.Thread | None = None
        self._single_goal_handle = None
        self._internal_goal_publishing = False

        # Home Pose State
        self.home_pose = None

        # QoS Profiles
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        transient_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )

        # Publishers
        self.cmd_vel_pub = self.create_publisher(
            Twist,
            self.config.get('cmd_vel_topic', '/cmd_vel'),
            10
        )
        self.cmd_vel_smoothed_pub = self.create_publisher(
            Twist,
            '/cmd_vel_smoothed',
            10
        )
        self.gui_estop_pub = self.create_publisher(
            Bool,
            '/gui/estop',
            10
        )
        self.initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped,
            '/initialpose',
            10
        )
        self.initial_pose_transient_pub = self.create_publisher(
            PoseWithCovarianceStamped,
            '/initialpose',
            transient_qos
        )
        self.goal_pose_pub = self.create_publisher(
            PoseStamped,
            '/goal_pose',
            10
        )
        self.reinit_client = self.create_client(Empty, '/reinitialize_global_localization')

        # Forward any incoming /goal_pose directly to the Nav2 action server
        self.goal_pose_sub = self.create_subscription(
            PoseStamped,
            '/goal_pose',
            self._on_external_goal_pose,
            10
        )

        # Subscribers
        self.create_subscription(
            Odometry,
            self.config.get('odom_topic', '/odom'),
            self.odom_callback,
            10
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            self.config.get('amcl_pose_topic', '/amcl_pose'),
            self.amcl_pose_callback,
            10
        )
        self.create_subscription(
            OccupancyGrid,
            self.config.get('map_topic', '/map'),
            self.map_callback,
            map_qos
        )
        self.create_subscription(
            Path,
            self.config.get('plan_topic', '/plan'),
            self.plan_callback,
            10
        )
        self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            sensor_qos
        )
        self.create_subscription(
            Image,
            self.config.get('camera_topic', '/camera/camera/color/image_raw'),
            self.camera_callback,
            sensor_qos
        )
        self.create_subscription(
            NavSatFix,
            self.config.get('gps_topic', '/fix'),
            self.gps_callback,
            10
        )
        self.create_subscription(
            String,
            '/teensy/status',
            self.teensy_status_callback,
            10
        )

        # Standard ROS 2 Logging Subscription (/rosout)
        rosout_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.create_subscription(
            Log,
            '/rosout',
            self.rosout_callback,
            rosout_qos
        )

        # Costmaps Subscriptions (for Initial Pose visual alignment)
        self.create_subscription(
            OccupancyGrid,
            '/global_costmap/costmap',
            self.global_costmap_callback,
            map_qos
        )
        self.create_subscription(
            OccupancyGrid,
            '/local_costmap/costmap',
            self.local_costmap_callback,
            map_qos
        )

        # 3D Dense PointCloud Subscriptions (Livox Mid-360 & FAST-LIO)
        self.create_subscription(
            PointCloud2,
            '/cloud_registered',
            self.registered_cloud_callback,
            sensor_qos
        )
        self.create_subscription(
            PointCloud2,
            '/Laser_map',
            self.laser_map_callback,
            sensor_qos
        )
        self.create_subscription(
            PointCloud2,
            '/livox/lidar_pc2',
            self.raw_cloud_callback,
            sensor_qos
        )
        self.create_subscription(
            Odometry,
            '/Odometry',
            self.fastlio_odom_callback,
            10
        )

        # TF Buffer and Listener for high-rate continuous map-to-robot pose tracking
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 20Hz continuous TF lookup timer (tracks map -> base_footprint real-time pose)
        self.tf_timer = self.create_timer(0.05, self._tf_pose_update)

        # 10Hz watchdog timer for velocity auto-stop
        self.watchdog_timer = self.create_timer(0.1, self.watchdog_check)
        self.get_logger().info("AMR Web GUI ROS Bridge Node initialized successfully.")

    def _tf_pose_update(self):
        """Continuously updates map_x, map_y, map_yaw via TF (map -> base_footprint, or odom fallback during mapping)."""
        for parent_frame in ('map', 'odom'):
            try:
                t = self.tf_buffer.lookup_transform(
                    parent_frame,
                    'base_footprint',
                    rclpy.time.Time(),
                    timeout=rclpy.duration.Duration(seconds=0.02)
                )
                tx = t.transform.translation.x
                ty = t.transform.translation.y
                rot = t.transform.rotation
                tyaw = quaternion_to_yaw(rot.x, rot.y, rot.z, rot.w)
                with self.lock:
                    self.telemetry['map_x'] = round(float(tx), 3)
                    self.telemetry['map_y'] = round(float(ty), 3)
                    self.telemetry['map_yaw'] = round(float(tyaw), 3)
                    if parent_frame == 'map':
                        self.telemetry['has_amcl_pose'] = True
                    self._last_tf_pose_time = time.time()
                return
            except Exception:
                continue

    def _generate_placeholder_frame(self, message="Waiting for camera..."):
        """Generates a clean synthetic placeholder frame when camera is not broadcasting."""
        img = np.zeros((360, 640, 3), dtype=np.uint8)
        img[:] = (26, 32, 44)  # Dark slate background
        # Grid lines
        for y in range(0, 360, 40):
            cv2.line(img, (0, y), (640, y), (35, 45, 60), 1)
        for x in range(0, 640, 40):
            cv2.line(img, (x, 0), (x, 360), (35, 45, 60), 1)

        cv2.circle(img, (320, 160), 40, (0, 180, 255), 2)
        cv2.putText(img, "AMR VISION FEED", (200, 168), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 180, 255), 2)
        cv2.putText(img, message, (160, 240), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1)
        ret, jpeg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ret:
            with self.lock:
                self._cached_placeholder = jpeg.tobytes()
                if not self.latest_jpeg:
                    self.latest_jpeg = self._cached_placeholder

    def fastlio_odom_callback(self, msg: Odometry):
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        yaw = quaternion_to_yaw(ori.x, ori.y, ori.z, ori.w)
        with self.lock:
            self.last_fastlio_odom_time = time.time()
            if not self.telemetry['has_amcl_pose']:
                self.telemetry['map_x'] = round(pos.x, 3)
                self.telemetry['map_y'] = round(pos.y, 3)
                self.telemetry['map_yaw'] = round(yaw, 3)

    def odom_callback(self, msg: Odometry):
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        yaw = quaternion_to_yaw(ori.x, ori.y, ori.z, ori.w)
        lin_v = msg.twist.twist.linear.x
        ang_w = msg.twist.twist.angular.z

        with self.lock:
            self.telemetry['odom_x'] = round(pos.x, 3)
            self.telemetry['odom_y'] = round(pos.y, 3)
            self.telemetry['odom_yaw'] = round(yaw, 3)
            self.telemetry['linear_vel'] = round(lin_v, 2)
            self.telemetry['angular_vel'] = round(ang_w, 2)
            self.telemetry['last_odom_time'] = time.time()
            fastlio_active = (time.time() - self.last_fastlio_odom_time) < 1.0
            if not self.telemetry['has_amcl_pose'] and not fastlio_active and (time.time() - self._last_tf_pose_time) > 0.5:
                self.telemetry['map_x'] = self.telemetry['odom_x']
                self.telemetry['map_y'] = self.telemetry['odom_y']
                self.telemetry['map_yaw'] = self.telemetry['odom_yaw']

    def amcl_pose_callback(self, msg: PoseWithCovarianceStamped):
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        yaw = quaternion_to_yaw(ori.x, ori.y, ori.z, ori.w)

        with self.lock:
            # Prefer live 20Hz TF (map -> base_footprint) when active; only fall back to
            # discrete /amcl_pose updates if TF lookup hasn't succeeded recently.
            if (time.time() - self._last_tf_pose_time) > 0.5:
                self.telemetry['map_x'] = round(pos.x, 3)
                self.telemetry['map_y'] = round(pos.y, 3)
                self.telemetry['map_yaw'] = round(yaw, 3)
            self.telemetry['has_amcl_pose'] = True

    def gps_callback(self, msg: NavSatFix):
        with self.lock:
            self.telemetry['gps_lat'] = round(msg.latitude, 6)
            self.telemetry['gps_lon'] = round(msg.longitude, 6)
            self.telemetry['gps_alt'] = round(msg.altitude, 2)
            self.telemetry['gps_status'] = msg.status.status

    def _transform_points_to_map(self, pts_np, source_frame, stamp):
        """Transforms Nx3 numpy points from source_frame into fixed 'map' (or 'odom' fallback) at stamp."""
        if not source_frame or source_frame in ('map', 'camera_init', 'odom'):
            return pts_np, source_frame or 'map'
        for target_frame in ('map', 'odom'):
            try:
                try:
                    tf = self.tf_buffer.lookup_transform(
                        target_frame,
                        source_frame,
                        Time.from_msg(stamp),
                        timeout=rclpy.duration.Duration(seconds=0.03)
                    )
                except Exception:
                    tf = self.tf_buffer.lookup_transform(
                        target_frame,
                        source_frame,
                        Time(),
                        timeout=rclpy.duration.Duration(seconds=0.02)
                    )
                q = tf.transform.rotation
                x, y, z, w = q.x, q.y, q.z, q.w
                rot_mat = np.array([
                    [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
                    [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
                    [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)]
                ], dtype=np.float32)
                trans = np.array([
                    tf.transform.translation.x,
                    tf.transform.translation.y,
                    tf.transform.translation.z
                ], dtype=np.float32)
                return (pts_np @ rot_mat.T) + trans, target_frame
            except Exception:
                continue
        return pts_np, source_frame

    def scan_callback(self, msg: LaserScan):
        """Downsamples 2D LaserScan into local and map-synchronized Cartesian points."""
        points = []
        ranges = msg.ranges
        step = max(1, len(ranges) // 120)
        for i in range(0, len(ranges), step):
            r = ranges[i]
            if msg.range_min <= r <= msg.range_max and not math.isinf(r) and not math.isnan(r):
                ang = msg.angle_min + i * msg.angle_increment
                points.append([round(r * math.cos(ang), 3), round(r * math.sin(ang), 3)])

        world_points = []
        world_frame = ""
        if points:
            pts_xyz = np.zeros((len(points), 3), dtype=np.float32)
            pts_xyz[:, :2] = np.array(points, dtype=np.float32)
            src_frame = str(msg.header.frame_id) or 'base_footprint'
            w_pts, out_frame = self._transform_points_to_map(pts_xyz, src_frame, msg.header.stamp)
            if out_frame in ('map', 'odom'):
                world_points = np.round(w_pts[:, :2], 3).tolist()
                world_frame = out_frame

        with self.lock:
            self.latest_scan_points = points
            self.latest_scan_world_points = world_points
            self.scan_world_frame_id = world_frame
            self.last_scan_time = time.time()

    def camera_callback(self, msg: Image):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            # Resize if necessary to save bandwidth
            h, w = cv_img.shape[:2]
            if w > 640:
                scale = 640.0 / w
                cv_img = cv2.resize(cv_img, (640, int(h * scale)), interpolation=cv2.INTER_AREA)

            ret, jpeg = cv2.imencode('.jpg', cv_img, [cv2.IMWRITE_JPEG_QUALITY, 65])
            if ret:
                with self.lock:
                    self.latest_jpeg = jpeg.tobytes()
                    self.telemetry['last_camera_time'] = time.time()
        except Exception as e:
            self.get_logger().warn(f"Camera frame decode failed: {e}")

    def map_callback(self, msg: OccupancyGrid):
        width = msg.info.width
        height = msg.info.height
        resolution = msg.info.resolution
        origin_x = msg.info.origin.position.x
        origin_y = msg.info.origin.position.y

        if width <= 0 or height <= 0:
            return

        # msg.data is 1D array of int8 (-1: unknown, 0: free, 100: occupied)
        raw_data = np.array(msg.data, dtype=np.int8).reshape((height, width))

        # Convert to RGBA for canvas rendering:
        # Unknown (-1) -> Dark Gray [30, 36, 48, 255]
        # Free space (0) -> Clean light gray [225, 230, 235, 255]
        # Obstacles (>50) -> Red/Black [255, 60, 60, 255]
        # Intermediate / In-between costmap -> Dark gradient
        rgba = np.zeros((height, width, 4), dtype=np.uint8)

        # Free space
        free_mask = (raw_data == 0)
        rgba[free_mask] = [230, 235, 240, 255]

        # Unknown space
        unknown_mask = (raw_data < 0)
        rgba[unknown_mask] = [28, 34, 46, 255]

        # Occupied
        occupied_mask = (raw_data > 50)
        rgba[occupied_mask] = [255, 50, 70, 255]

        # In-between gradient (e.g. inflation / 1 to 50)
        mid_mask = (raw_data > 0) & (raw_data <= 50)
        if np.any(mid_mask):
            rgba[mid_mask] = [180, 190, 205, 255]

        # In ROS OccupancyGrid, row 0 is at bottom (origin_y). For standard image, flip vertically
        rgba = np.flipud(rgba)

        ret, png = cv2.imencode('.png', rgba)
        if ret:
            png_b64 = base64.b64encode(png).decode('utf-8')
            with self.lock:
                self.map_grid = raw_data
                self.map_grid_info = {
                    'width': width,
                    'height': height,
                    'resolution': resolution,
                    'origin_x': origin_x,
                    'origin_y': origin_y
                }
                self.map_data['has_map'] = True
                self.map_data['width'] = width
                self.map_data['height'] = height
                self.map_data['resolution'] = resolution
                self.map_data['origin_x'] = origin_x
                self.map_data['origin_y'] = origin_y
                self.map_data['png_base64'] = png_b64
                self.map_data['timestamp'] = time.time()
                self.telemetry['last_map_time'] = time.time()

    def _process_costmap(self, msg: OccupancyGrid, is_local: bool = False):
        width = msg.info.width
        height = msg.info.height
        resolution = msg.info.resolution
        origin_x = msg.info.origin.position.x
        origin_y = msg.info.origin.position.y

        if width <= 0 or height <= 0:
            return None

        raw_data = np.array(msg.data, dtype=np.int8).reshape((height, width))
        rgba = np.zeros((height, width, 4), dtype=np.uint8)

        # Lethal obstacles (cost >= 99)
        lethal_mask = (raw_data >= 99)
        if is_local:
            rgba[lethal_mask] = [255, 30, 90, 220]  # Bright neon magenta/red for local obstacles
        else:
            rgba[lethal_mask] = [255, 75, 45, 200]  # Coral red for global lethal

        # Inflation / gradient costs (0 < cost < 99)
        inf_mask = (raw_data > 0) & (raw_data < 99)
        if np.any(inf_mask):
            costs = raw_data[inf_mask].astype(np.float32) / 98.0
            if is_local:
                rgba[inf_mask, 0] = (255 * (0.8 + 0.2 * costs)).astype(np.uint8)
                rgba[inf_mask, 1] = (210 * (1.0 - 0.4 * costs)).astype(np.uint8)
                rgba[inf_mask, 2] = np.full_like(costs, 20, dtype=np.uint8)
                rgba[inf_mask, 3] = (50 + 130 * costs).astype(np.uint8)
            else:
                rgba[inf_mask, 0] = (80 * costs).astype(np.uint8)
                rgba[inf_mask, 1] = (140 * (1.0 - 0.3 * costs)).astype(np.uint8)
                rgba[inf_mask, 2] = (255 * (0.6 + 0.4 * costs)).astype(np.uint8)
                rgba[inf_mask, 3] = (35 + 110 * costs).astype(np.uint8)

        # Flip vertically to match standard canvas coordinates
        rgba = np.flipud(rgba)
        ret, png = cv2.imencode('.png', rgba)
        if ret:
            return {
                'has_costmap': True,
                'width': width,
                'height': height,
                'resolution': resolution,
                'origin_x': origin_x,
                'origin_y': origin_y,
                'png_base64': base64.b64encode(png).decode('utf-8'),
                'timestamp': time.time()
            }
        return None

    def global_costmap_callback(self, msg: OccupancyGrid):
        res = self._process_costmap(msg, is_local=False)
        if res:
            with self.lock:
                self.global_costmap = res

    def local_costmap_callback(self, msg: OccupancyGrid):
        res = self._process_costmap(msg, is_local=True)
        if res:
            with self.lock:
                self.local_costmap = res

    def mark_cloud_requested(self):
        """Called when a web client requests /api/pointcloud to enable active 3D cloud processing."""
        self.last_cloud_requested_time = time.time()

    def laser_map_callback(self, msg: PointCloud2):
        now = time.time()
        # Fast-LIO publishes accumulated global 3D SLAM map (/Laser_map) every 1s
        if now - self.last_cloud_requested_time > 4.0:
            return
        if now - self.last_laser_map_time < 0.7:
            return
        try:
            pts = pc2.read_points_numpy(msg, field_names=('x', 'y', 'z'))
            if pts is None or len(pts) == 0:
                return
            valid_mask = np.isfinite(pts).all(axis=1)
            pts = pts[valid_mask]
            n = len(pts)
            target_pts = 25000
            if n > target_pts:
                step = n // target_pts
                pts = pts[::step]
            points_list = np.round(pts, 3).tolist()
            with self.lock:
                self.latest_laser_map_points = points_list
                self.laser_map_frame_id = str(msg.header.frame_id) or 'camera_init'
                self.last_laser_map_time = now
        except Exception:
            pass

    def registered_cloud_callback(self, msg: PointCloud2):
        self.last_registered_cloud_time = time.time()
        self.cloud_callback(msg)

    def raw_cloud_callback(self, msg: PointCloud2):
        # Avoid mixing raw livox_frame scans with FAST-LIO /cloud_registered during 3D mapping
        if (time.time() - self.last_registered_cloud_time) < 1.0:
            return
        self.cloud_callback(msg)

    def cloud_callback(self, msg: PointCloud2):
        now = time.time()
        # If nobody has requested 3D point cloud in last 3s, skip unpack to save CPU
        if now - self.last_cloud_requested_time > 3.0:
            return
        # Throttle to ~5Hz
        if now - self.last_cloud_time < 0.18:
            return
        try:
            pts = pc2.read_points_numpy(msg, field_names=('x', 'y', 'z'))
            if pts is None or len(pts) == 0:
                return
            valid_mask = np.isfinite(pts).all(axis=1)
            pts = pts[valid_mask]
            n = len(pts)
            target_pts = 8000
            if n > target_pts:
                step = n // target_pts
                pts = pts[::step]
            src_frame = str(msg.header.frame_id)
            pts_transformed, out_frame = self._transform_points_to_map(
                pts.astype(np.float32), src_frame, msg.header.stamp
            )
            points_list = np.round(pts_transformed, 3).tolist()
            with self.lock:
                self.latest_cloud_points = points_list
                self.cloud_frame_id = out_frame
                self.last_cloud_time = now
        except Exception:
            pass

    def plan_callback(self, msg: Path):
        points = []
        for p in msg.poses:
            points.append({
                'x': round(p.pose.position.x, 3),
                'y': round(p.pose.position.y, 3)
            })
        with self.lock:
            self.planned_path = points

    def set_process_manager(self, process_manager):
        """Connects process manager log buffers so ROS 2 logs can be routed to the GUI terminal."""
        self.process_manager = process_manager

    def rosout_callback(self, msg: Log):
        """Captures ROS 2 logging messages from all nodes and appends them to GUI process logs."""
        if not self.process_manager:
            return
        if msg.name == 'amr_web_gui_node':
            return

        timestamp = time.strftime("[%H:%M:%S] ")
        formatted = f"{timestamp}[{msg.name}] {msg.msg}"

        with self.process_manager.lock:
            self.process_manager.logs['system'].append(formatted)
            name_lower = msg.name.lower()
            if any(k in name_lower for k in ('motor', 'bridge', 'arduino', 'teensy', 'odometry', 'imu', 'witmotion', 'livox', 'camera', 'pointcloud', 'robot_state')):
                self.process_manager.logs['robot_base'].append(formatted)
            elif any(k in name_lower for k in ('nav2', 'controller', 'planner', 'bt_navigator', 'behavior', 'smoother', 'costmap')):
                self.process_manager.logs['navigation'].append(formatted)
            elif any(k in name_lower for k in ('slam', 'mapping', 'cartographer', 'map_saver')):
                self.process_manager.logs['mapping'].append(formatted)

    def teensy_status_callback(self, msg: String):
        try:
            data = json.loads(msg.data)
            cancel_single_goal = None
            do_cancel = False
            hw_estop_triggered = False

            with self.lock:
                prev_fault = self.telemetry['emergency_stop']
                prev_hw_estop = self.telemetry.get('hw_emergency_stop', False)
                teensy_em = int(float(data.get('EM', 0)))
                self.telemetry['teensy_em'] = teensy_em
                self.telemetry['teensy_alm1'] = data.get('ALM1', 0)
                self.telemetry['teensy_alm2'] = data.get('ALM2', 0)
                self.telemetry['teensy_alm3'] = data.get('ALM3', 0)
                self.telemetry['teensy_alm4'] = data.get('ALM4', 0)

                hw_estop = bool(data.get('hw_emergency_stop', teensy_em == 1))
                is_em_active = bool(data.get('emergency_stop', False) or hw_estop or self.gui_estop_active)

                self.telemetry['hw_emergency_stop'] = hw_estop
                self.telemetry['gui_emergency_stop'] = self.gui_estop_active
                self.telemetry['emergency_stop'] = is_em_active
                self.telemetry['hardware_fault'] = is_em_active
                self.telemetry['active_alarms'] = []
                self.telemetry['driving_enabled'] = not is_em_active
                self.telemetry['last_teensy_time'] = time.time()

                new_fault = is_em_active
                hw_estop_triggered = (hw_estop and not prev_hw_estop)

                if hw_estop_triggered:
                    self.target_linear = 0.0
                    self.target_angular = 0.0
                    self.planned_path = []

                # Auto-cancel running mission when emergency stop occurs
                if new_fault and not prev_fault:
                    if self._single_goal_handle is not None:
                        cancel_single_goal = self._single_goal_handle
                        self._single_goal_handle = None
                    if self._wp_status == 'running':
                        self.get_logger().warn(
                            'Emergency stop detected — auto-cancelling waypoint mission!'
                        )
                        self.telemetry['alarm_cancelled_mission'] = True
                        do_cancel = True
                elif not new_fault and prev_fault:
                    self.telemetry['alarm_cancelled_mission'] = False

            if hw_estop_triggered:
                self.get_logger().warn('🛑 HARDWARE EMERGENCY STOP PRESSED! Commanding 0 velocity and halting navigation.')
                zero_twist = Twist()
                self.cmd_vel_pub.publish(zero_twist)
                self.cmd_vel_smoothed_pub.publish(zero_twist)

            if cancel_single_goal is not None:
                try:
                    cancel_single_goal.cancel_goal_async()
                except Exception as e:
                    self.get_logger().warn(f"Failed to cancel single goal on E-Stop: {e}")

            if do_cancel:
                self.cancel_waypoint_mission()

        except Exception:
            pass

    def send_cmd_vel(self, linear, angular):
        """Updates target teleop velocity and publishes to /cmd_vel."""
        with self.lock:
            if self.telemetry.get('hardware_fault', False):
                linear = 0.0
                angular = 0.0

        max_lin = float(self.config.get('max_linear_speed', 1.0))
        max_ang = float(self.config.get('max_angular_speed', 2.0))

        # Clamp values
        clamped_lin = max(-max_lin, min(max_lin, float(linear)))
        clamped_ang = max(-max_ang, min(max_ang, float(angular)))

        msg = Twist()
        msg.linear.x = clamped_lin
        msg.angular.z = clamped_ang

        self.cmd_vel_pub.publish(msg)
        with self.lock:
            self.last_cmd_vel_time = time.time()
            self.target_linear = clamped_lin
            self.target_angular = clamped_ang

    def emergency_stop(self):
        """Instantly stops robot velocity, cancels Nav2 goals, and notifies hardware bridge."""
        self.get_logger().warn("🛑 EMERGENCY STOP TRIGGERED: Cancelling all goals and commanding 0 velocity.")
        
        # 1. Cancel waypoint mission and active Nav2 action goals
        try:
            self.cancel_waypoint_mission()
        except Exception as e:
            self.get_logger().warn(f"E-Stop cancel waypoint mission error: {e}")

        # Also cancel single Nav2 action goal if running
        if self._single_goal_handle is not None:
            try:
                self.get_logger().info("[Nav2] Cancelling active single goal on Emergency Stop...")
                self._single_goal_handle.cancel_goal_async()
            except Exception as e:
                self.get_logger().warn(f"Failed to cancel single goal: {e}")
            self._single_goal_handle = None

        # 2. Command 0 velocity on both /cmd_vel and /cmd_vel_smoothed
        zero_twist = Twist()
        zero_twist.linear.x = 0.0
        zero_twist.angular.z = 0.0
        self.cmd_vel_pub.publish(zero_twist)
        self.cmd_vel_smoothed_pub.publish(zero_twist)

        # 3. Trigger hardware estop directly on /gui/estop
        em_msg = Bool()
        em_msg.data = True
        self.gui_estop_pub.publish(em_msg)

        # 4. Clear internal path and reset velocities
        with self.lock:
            self.gui_estop_active = True
            self.telemetry['gui_emergency_stop'] = True
            self.telemetry['emergency_stop'] = True
            self.telemetry['hardware_fault'] = True
            self.telemetry['driving_enabled'] = False
            self.target_linear = 0.0
            self.target_angular = 0.0
            self.last_cmd_vel_time = time.time()
            self.planned_path = []

    def clear_emergency_stop(self):
        """Clears GUI emergency stop flag and notifies hardware bridge."""
        self.get_logger().info("GUI Emergency Stop released.")
        em_msg = Bool()
        em_msg.data = False
        self.gui_estop_pub.publish(em_msg)
        with self.lock:
            self.gui_estop_active = False
            self.telemetry['gui_emergency_stop'] = False
            hw_estop = bool(self.telemetry.get('hw_emergency_stop', False))
            self.telemetry['emergency_stop'] = hw_estop
            self.telemetry['hardware_fault'] = hw_estop
            self.telemetry['driving_enabled'] = not hw_estop

    def clear_map(self):
        """Clears the current active map data, costmaps, planned path, and pointcloud points."""
        with self.lock:
            self.map_data = {
                'has_map': False,
                'width': 0,
                'height': 0,
                'resolution': 0.05,
                'origin_x': 0.0,
                'origin_y': 0.0,
                'png_base64': None,
                'timestamp': time.time()
            }
            self.global_costmap = {
                'has_costmap': False,
                'width': 0,
                'height': 0,
                'resolution': 0.05,
                'origin_x': 0.0,
                'origin_y': 0.0,
                'png_base64': None,
                'timestamp': time.time()
            }
            self.local_costmap = {
                'has_costmap': False,
                'width': 0,
                'height': 0,
                'resolution': 0.05,
                'origin_x': 0.0,
                'origin_y': 0.0,
                'png_base64': None,
                'timestamp': time.time()
            }
            self.planned_path = []
            self.latest_scan_points = []
            self.latest_scan_world_points = []
            self.scan_world_frame_id = ""
            self.latest_cloud_points = []
            self.latest_laser_map_points = []
            self.last_laser_map_time = 0.0
            self._last_tf_pose_time = 0.0
            self.telemetry['has_amcl_pose'] = False
            self.map_grid = None
            self.map_grid_info = None
        self.get_logger().info("Map data, costmaps, and vision pointcloud cleared from memory.")

    def load_pcd_map(self, pcd_path: str):
        """Loads a 3D PCD point cloud map into memory for full 3D visualization during navigation."""
        if not pcd_path or not os.path.exists(pcd_path):
            return False
        try:
            sys.path.append("/home/gyrotronics/amr_ws/src/amr_bringup/scripts")
            from pcd_to_ply import parse_pcd
            pts = parse_pcd(pcd_path)
            if pts and len(pts) > 0:
                n = len(pts)
                target_pts = 35000
                if n > target_pts:
                    step = n // target_pts
                    pts = pts[::step]
                points_list = [[round(p[0], 3), round(p[1], 3), round(p[2], 3)] for p in pts]
                with self.lock:
                    self.latest_laser_map_points = points_list
                    self.laser_map_frame_id = 'map'
                    self.last_laser_map_time = time.time()
                self.get_logger().info(f"[3D Nav] Loaded {len(points_list)} 3D points from {pcd_path} into navigation view")
                return True
        except Exception as e:
            self.get_logger().warn(f"[3D Nav] Failed loading PCD map {pcd_path}: {e}")
        return False

    def set_initial_pose(self, x, y, yaw):
        """Publishes 2D Pose Estimate to /initialpose for AMCL (standard & transient-local QoS)."""
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = Time().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.position.z = 0.0

        q = yaw_to_quaternion(float(yaw))
        msg.pose.pose.orientation.x = q['x']
        msg.pose.pose.orientation.y = q['y']
        msg.pose.pose.orientation.z = q['z']
        msg.pose.pose.orientation.w = q['w']

        # Covariance standard default
        cov = [0.0] * 36
        cov[0] = 0.25   # X variance
        cov[7] = 0.25   # Y variance
        cov[35] = 0.068 # Yaw variance (~15 deg)
        msg.pose.covariance = cov

        # Publish to both standard and transient-local for guaranteed AMCL pickup
        self.initial_pose_pub.publish(msg)
        self.initial_pose_transient_pub.publish(msg)

        # Immediately update local telemetry pose so GUI snaps to pose without lag
        with self.lock:
            self.telemetry['map_x'] = round(float(x), 3)
            self.telemetry['map_y'] = round(float(y), 3)
            self.telemetry['map_yaw'] = round(float(yaw), 3)
            self.telemetry['has_amcl_pose'] = True

        self.get_logger().info(f"Published /initialpose: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}")

    def auto_align_initial_pose(self, seed_x=None, seed_y=None, seed_yaw=None, map_file=None):
        """
        Automatically computes and sets 2D Initial Pose for AMCL and locks global/local frames.
        1. Checks for a saved pose file (.pose.json) associated with map_file.
        2. Falls back to current odometry or (0.0, 0.0, 0.0).
        3. If live LiDAR scan and static map grid are available, runs a fast correlative scan-to-map
           matcher around the seed to snap to physical room walls.
        4. Broadcasts to /initialpose to immediately lock AMCL's map -> odom transform.
        """
        x0 = 0.0
        y0 = 0.0
        yaw0 = 0.0
        pose_path = None

        # Step 1: Check saved map pose file
        if map_file and isinstance(map_file, str):
            pose_path = os.path.splitext(map_file)[0] + '.pose.json'
            if os.path.exists(pose_path):
                try:
                    with open(pose_path, 'r') as pf:
                        pdata = json.load(pf)
                        x0 = float(pdata.get('x', 0.0))
                        y0 = float(pdata.get('y', 0.0))
                        yaw0 = float(pdata.get('yaw', 0.0))
                        self.get_logger().info(f"[Auto-Pose] Loaded saved pose from {pose_path}: ({x0:.2f}, {y0:.2f}, {yaw0:.2f})")
                except Exception as e:
                    self.get_logger().warn(f"Failed to read pose file {pose_path}: {e}")

        # If user explicitly passed seed values, override:
        if seed_x is not None and str(seed_x).strip() != '':
            x0 = float(seed_x)
        if seed_y is not None and str(seed_y).strip() != '':
            y0 = float(seed_y)
        if seed_yaw is not None and str(seed_yaw).strip() != '':
            yaw0 = float(seed_yaw)
        elif x0 == 0.0 and y0 == 0.0 and yaw0 == 0.0:
            with self.lock:
                odom_fresh = (time.time() - self.telemetry.get('last_odom_time', 0)) < 2.0
                if odom_fresh and (abs(self.telemetry.get('odom_x', 0.0)) > 0.01 or abs(self.telemetry.get('odom_y', 0.0)) > 0.01):
                    x0 = float(self.telemetry.get('odom_x', 0.0))
                    y0 = float(self.telemetry.get('odom_y', 0.0))
                    yaw0 = float(self.telemetry.get('odom_yaw', 0.0))

        # Step 2: Correlative Scan-to-Map Matching Refinement
        best_x = x0
        best_y = y0
        best_yaw = yaw0
        best_score = 0.0

        with self.lock:
            grid = self.map_grid
            info = self.map_grid_info
            scan_pts = list(self.latest_scan_points)

        if grid is not None and info is not None and len(scan_pts) >= 15:
            try:
                pts_arr = np.array(scan_pts, dtype=np.float32)
                dists = np.hypot(pts_arr[:, 0], pts_arr[:, 1])
                valid = (dists >= 0.25) & (dists <= 15.0)
                pts = pts_arr[valid]
                if len(pts) > 80:
                    step = len(pts) // 80
                    pts = pts[::step]

                if len(pts) >= 15:
                    w = info['width']
                    h = info['height']
                    res = info['resolution']
                    ox = info['origin_x']
                    oy = info['origin_y']

                    walls = (grid > 50)
                    from scipy.ndimage import binary_dilation
                    dilated_walls = binary_dilation(walls)
                    wall_weights = np.where(walls, 2.0, np.where(dilated_walls, 1.0, 0.0)).astype(np.float32)

                    has_seed = (seed_x is not None and str(seed_x).strip() != '') or (pose_path and os.path.exists(pose_path))

                    # If no seed was provided, perform Full Map Global Search across free space
                    if not has_seed and (x0 == 0.0 and y0 == 0.0):
                        free_y, free_x = np.where(grid == 0)
                        if len(free_y) > 0:
                            step_free = max(1, len(free_y) // 160)
                            cand_wx = ox + free_x[::step_free] * res
                            cand_wy = oy + free_y[::step_free] * res
                            angles = np.linspace(0, 2 * np.pi, 16, endpoint=False)

                            for a in angles:
                                cos_a = np.cos(a)
                                sin_a = np.sin(a)
                                rot_x = pts[:, 0] * cos_a - pts[:, 1] * sin_a
                                rot_y = pts[:, 0] * sin_a + pts[:, 1] * cos_a

                                for cx, cy in zip(cand_wx, cand_wy):
                                    wx = cx + rot_x
                                    wy = cy + rot_y
                                    mx = np.clip(np.floor((wx - ox) / res).astype(np.int32), 0, w - 1)
                                    my = np.clip(np.floor((wy - oy) / res).astype(np.int32), 0, h - 1)
                                    score = float(np.sum(wall_weights[my, mx]))
                                    if score > best_score:
                                        best_score = score
                                        best_x = float(cx)
                                        best_y = float(cy)
                                        best_yaw = float(a)

                            x0, y0, yaw0 = best_x, best_y, best_yaw

                    # Stage 1: Coarse search (covers +/- 0.8m and +/- 45 deg)
                    c_dx_range = np.linspace(-0.80, 0.80, 9)     # 20cm steps
                    c_dy_range = np.linspace(-0.80, 0.80, 9)
                    c_dyaw_range = np.linspace(-0.78, 0.78, 9)   # ~11 deg steps

                    for dyaw in c_dyaw_range:
                        test_yaw = yaw0 + dyaw
                        cos_y = np.cos(test_yaw)
                        sin_y = np.sin(test_yaw)
                        rot_x = pts[:, 0] * cos_y - pts[:, 1] * sin_y
                        rot_y = pts[:, 0] * sin_y + pts[:, 1] * cos_y

                        for dx in c_dx_range:
                            test_x = x0 + dx
                            for dy in c_dy_range:
                                test_y = y0 + dy
                                wx = test_x + rot_x
                                wy = test_y + rot_y
                                mx = np.floor((wx - ox) / res).astype(np.int32)
                                my = np.floor((wy - oy) / res).astype(np.int32)
                                in_bounds = (mx >= 0) & (mx < w) & (my >= 0) & (my < h)
                                if np.any(in_bounds):
                                    score = float(np.sum(wall_weights[my[in_bounds], mx[in_bounds]]))
                                    if score > best_score:
                                        best_score = score
                                        best_x = test_x
                                        best_y = test_y
                                        best_yaw = test_yaw

                    # Stage 2: Fine refinement around best coarse match (+/- 0.15m and +/- 7 deg)
                    if best_score > 0:
                        f_dx_range = np.linspace(-0.15, 0.15, 11)   # 3cm steps
                        f_dy_range = np.linspace(-0.15, 0.15, 11)
                        f_dyaw_range = np.linspace(-0.12, 0.12, 9)  # ~1.7 deg steps
                        coarse_x, coarse_y, coarse_yaw = best_x, best_y, best_yaw

                        for dyaw in f_dyaw_range:
                            test_yaw = coarse_yaw + dyaw
                            cos_y = np.cos(test_yaw)
                            sin_y = np.sin(test_yaw)
                            rot_x = pts[:, 0] * cos_y - pts[:, 1] * sin_y
                            rot_y = pts[:, 0] * sin_y + pts[:, 1] * cos_y

                            for dx in f_dx_range:
                                test_x = coarse_x + dx
                                for dy in f_dy_range:
                                    test_y = coarse_y + dy
                                    wx = test_x + rot_x
                                    wy = test_y + rot_y
                                    mx = np.floor((wx - ox) / res).astype(np.int32)
                                    my = np.floor((wy - oy) / res).astype(np.int32)
                                    in_bounds = (mx >= 0) & (mx < w) & (my >= 0) & (my < h)
                                    if np.any(in_bounds):
                                        score = float(np.sum(wall_weights[my[in_bounds], mx[in_bounds]]))
                                        if score > best_score:
                                            best_score = score
                                            best_x = test_x
                                            best_y = test_y
                                            best_yaw = test_yaw

                    max_possible = len(pts) * 2.0
                    norm_score = round(best_score / max(1.0, max_possible), 3)
                    min_accept = 0.25 if has_seed else 0.35
                    if norm_score < min_accept:
                        self.get_logger().warn(
                            f"[Auto-Pose] Scan matcher score too low ({norm_score:.2f} < {min_accept:.2f}); keeping seed pose ({x0:.2f}, {y0:.2f}, {yaw0:.2f})"
                        )
                        best_x, best_y, best_yaw = x0, y0, yaw0
                    else:
                        self.get_logger().info(f"[Auto-Pose] Scan Matcher: score={norm_score:.2f}, refined pose: ({best_x:.2f}, {best_y:.2f}, {best_yaw:.2f})")
            except Exception as e:
                self.get_logger().warn(f"[Auto-Pose] Scan matching fallback to seed: {e}")
                best_x, best_y, best_yaw = x0, y0, yaw0

        # Step 3: Broadcast initial pose to AMCL
        def _publish_burst():
            for i in range(3):
                self.set_initial_pose(best_x, best_y, best_yaw)
                time.sleep(0.4)

        threading.Thread(target=_publish_burst, daemon=True).start()

        return {
            'success': True,
            'x': round(float(best_x), 3),
            'y': round(float(best_y), 3),
            'yaw': round(float(best_yaw), 3),
            'score': round(float(best_score), 1)
        }

    def trigger_auto_initial_pose(self, map_file=None, delay=3.0):
        """
        Background trigger to automatically set initial pose and establish global/local frames
        upon Navigation startup without requiring manual operator intervention.
        """
        def _worker():
            self.get_logger().info(f"[Auto-Pose] Waiting for /map and /scan before auto-aligning initial pose...")
            time.sleep(delay)
            deadline = time.time() + 10.0
            while time.time() < deadline:
                with self.lock:
                    ready = (self.map_grid is not None) and (len(self.latest_scan_points) >= 15)
                if ready:
                    break
                time.sleep(0.4)
            res = self.auto_align_initial_pose(map_file=map_file)
            self.get_logger().info(
                f"[Auto-Pose] Automatically set Initial Pose: ({res['x']}, {res['y']}, {res['yaw']}). "
                f"Global (map) and Local (odom/base_link) frames established."
            )

        threading.Thread(target=_worker, daemon=True).start()

    def reinitialize_global_localization(self):
        """Calls AMCL's /reinitialize_global_localization service to spread particles across entire map."""
        if not self.reinit_client.wait_for_service(timeout_sec=1.5):
            self.get_logger().warn("AMCL /reinitialize_global_localization service not available")
            return False
        req = Empty.Request()
        self.reinit_client.call_async(req)
        return True

    def _on_external_goal_pose(self, msg: PoseStamped):
        """Catches external /goal_pose messages and forwards them to NavigateToPose action server."""
        if time.time() - getattr(self, '_last_internal_goal_time', 0.0) < 1.0:
            return
        x = msg.pose.position.x
        y = msg.pose.position.y
        q = msg.pose.orientation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        self.get_logger().info(f"[Nav2] External /goal_pose received: ({x:.2f}, {y:.2f}), forwarding to action server.")
        self._dispatch_nav_action_goal(msg)

    def set_nav_goal(self, x, y, yaw):
        """Sends single navigation goal to Nav2 NavigateToPose action server."""
        self._last_internal_goal_time = time.time()
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = Time().to_msg()
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = 0.0

        q = yaw_to_quaternion(float(yaw))
        msg.pose.orientation.x = q['x']
        msg.pose.orientation.y = q['y']
        msg.pose.orientation.z = q['z']
        msg.pose.orientation.w = q['w']

        self.get_logger().info(f"[Nav2] User Goal requested: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}")

        # Dispatch to Nav2 NavigateToPose Action Server so robot drives!
        self._dispatch_nav_action_goal(msg)

    def cancel_nav_goal(self):
        """Cancels single navigation goal if active."""
        if self._single_goal_handle is not None:
            try:
                self.get_logger().info("[Nav2] Cancelling active single goal on user request...")
                self._single_goal_handle.cancel_goal_async()
                self._single_goal_handle = None
                return True
            except Exception as e:
                self.get_logger().warn(f"Failed to cancel single goal: {e}")
        return False

    def set_home_pose(self, x, y, yaw):
        """Sets the home position."""
        with self.lock:
            self.home_pose = {'x': float(x), 'y': float(y), 'yaw': float(yaw)}
            self.get_logger().info(f"[Home] Home pose set: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}")

    def clear_home_pose(self):
        """Clears cached home position (e.g. when switching maps)."""
        with self.lock:
            self.home_pose = None

    def get_home_pose(self):
        """Returns the current home position dict or None."""
        with self.lock:
            return dict(self.home_pose) if self.home_pose is not None else None

    def _dispatch_nav_action_goal(self, pose_msg: PoseStamped):
        """Dispatches goal to the Nav2 /navigate_to_pose action server."""
        # Cancel any active waypoint mission so single/Home goals never fight a running patrol
        self.cancel_waypoint_mission()

        def _worker():
            if not self._nav_action_client.wait_for_server(timeout_sec=4.0):
                self.get_logger().error("[Nav2] /navigate_to_pose action server NOT available! Is Nav2 started?")
                return

            # Cancel any previous single goal if running
            if self._single_goal_handle is not None:
                try:
                    self.get_logger().info("[Nav2] Cancelling previous goal before sending new goal...")
                    self._single_goal_handle.cancel_goal_async()
                except Exception as e:
                    self.get_logger().warn(f"Failed to cancel previous goal: {e}")
                self._single_goal_handle = None

            goal = NavigateToPose.Goal()
            goal.pose = pose_msg
            self.get_logger().info("[Nav2] Action goal submitted to /navigate_to_pose!")

            send_future = self._nav_action_client.send_goal_async(
                goal,
                feedback_callback=self._single_goal_feedback
            )
            send_future.add_done_callback(self._single_goal_response_callback)

        threading.Thread(target=_worker, daemon=True).start()

    def _single_goal_feedback(self, feedback_msg):
        fb = feedback_msg.feedback
        rem_dist = getattr(fb, 'distance_remaining', None)
        if rem_dist is not None:
            with self.lock:
                self.telemetry['nav_distance_remaining'] = round(float(rem_dist), 2)

    def _single_goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn("[Nav2] Navigation goal was REJECTED by Nav2!")
            self._single_goal_handle = None
            return

        self.get_logger().info("✅ [Nav2] Navigation goal ACCEPTED! Robot is now navigating.")
        self._single_goal_handle = goal_handle
        res_future = goal_handle.get_result_async()
        res_future.add_done_callback(self._single_goal_result_callback)

    def _single_goal_result_callback(self, future):
        res = future.result()
        status = getattr(res, 'status', None)
        self.get_logger().info(f"[Nav2] Navigation goal completed with status {status}")
        self._single_goal_handle = None

    def watchdog_check(self):
        """Auto-stop robot if teleop command hasn't been refreshed within timeout."""
        with self.lock:
            elapsed = time.time() - self.last_cmd_vel_time
            if elapsed > self.timeout_sec and (self.target_linear != 0.0 or self.target_angular != 0.0):
                self.target_linear = 0.0
                self.target_angular = 0.0
                msg = Twist()
                self.cmd_vel_pub.publish(msg)

    def get_telemetry_snapshot(self):
        with self.lock:
            data = dict(self.telemetry)
            now = time.time()
            # Check camera freshness
            cam_active = (now - self.telemetry['last_camera_time']) < 2.0
            data['camera_active'] = cam_active
            # Check odom freshness
            odom_active = (now - self.telemetry['last_odom_time']) < 2.0
            data['odom_active'] = odom_active
            # Check teensy/hardware-bridge freshness (5 s timeout)
            teensy_active = self.telemetry['last_teensy_time'] > 0 and \
                            (now - self.telemetry['last_teensy_time']) < 5.0
            data['teensy_active'] = teensy_active
            return data

    def get_map_snapshot(self):
        with self.lock:
            return dict(self.map_data)

    def get_path_snapshot(self):
        with self.lock:
            return list(self.planned_path)

    def get_scan_snapshot(self):
        with self.lock:
            return {
                'points': list(self.latest_scan_points),
                'world_points': list(self.latest_scan_world_points),
                'frame_id': self.scan_world_frame_id,
                'timestamp': self.last_scan_time
            }

    def get_global_costmap_snapshot(self):
        with self.lock:
            return dict(self.global_costmap)

    def get_local_costmap_snapshot(self):
        with self.lock:
            return dict(self.local_costmap)

    def get_cloud_snapshot(self):
        with self.lock:
            has_map = len(self.latest_laser_map_points) > 0
            return {
                'has_3d_map': has_map,
                'map_points': list(self.latest_laser_map_points),
                'map_frame_id': self.laser_map_frame_id,
                'map_timestamp': self.last_laser_map_time,
                'scan_points': list(self.latest_cloud_points),
                'scan_frame_id': self.cloud_frame_id,
                'scan_timestamp': self.last_cloud_time,
                # Backward-compatible fields
                'points': list(self.latest_laser_map_points) if has_map else list(self.latest_cloud_points),
                'frame_id': self.laser_map_frame_id if has_map else self.cloud_frame_id,
                'timestamp': self.last_laser_map_time if has_map else self.last_cloud_time
            }

    def get_jpeg_frame(self):
        with self.lock:
            if self.latest_jpeg:
                return self.latest_jpeg
            if self._cached_placeholder:
                return self._cached_placeholder
        # Generate placeholder only once
        self._generate_placeholder_frame("Camera offline")
        with self.lock:
            return self._cached_placeholder or self.latest_jpeg

    # -------------------------------------------------------------------------
    # Waypoint Queue / Multi-Goal Navigation (with Loop & Dwell Time)
    # -------------------------------------------------------------------------

    def start_waypoint_mission(self, waypoints: list, loop_mode: str = 'none', loop_count: int = 1, dwell_time: float = 0.0):
        """
        Start a sequential waypoint mission with optional looping and waypoint hold times.

        Parameters
        ----------
        waypoints : list of dict — each with keys 'x', 'y', 'yaw', (optional) 'label'
        loop_mode : 'none' | 'count' | 'infinite'
        loop_count : int (e.g. 1, 2, 3...)
        dwell_time : float (hold time at each waypoint in seconds)
        """
        with self.lock:
            if self._wp_status == 'running':
                self.get_logger().warn('Waypoint mission already running. Cancel it first.')
                return False
            self.waypoint_queue = [dict(wp) for wp in waypoints]
            self._wp_pending = [dict(wp) for wp in waypoints]
            self._wp_index = 0
            self._wp_total = len(waypoints)
            self._wp_status = 'running'
            self._wp_loop_mode = loop_mode
            self._wp_loop_count = max(1, int(loop_count))
            self._wp_current_loop = 1
            self._wp_dwell_time = max(0.0, float(dwell_time))
            self._wp_is_holding = False
            self._wp_hold_remaining = 0.0
            self._wp_current_goal = None

        self.get_logger().info(
            f'Starting mission: {len(waypoints)} goals | loop_mode={loop_mode} '
            f'count={loop_count} | hold={dwell_time}s'
        )

        # Execute in a separate daemon thread so the ROS spin is not blocked
        self._wp_thread = threading.Thread(
            target=self._waypoint_runner, daemon=True
        )
        self._wp_thread.start()
        return True

    def cancel_waypoint_mission(self):
        """Cancel the ongoing waypoint mission."""
        with self.lock:
            if self._wp_status != 'running':
                return False
            self._wp_status = 'cancelled'
            self._wp_is_holding = False
            self._wp_hold_remaining = 0.0
            handle = self._wp_current_goal

        if handle is not None:
            try:
                # Cancel the active Nav2 goal
                cancel_future = handle.cancel_goal_async()
                cancel_future.add_done_callback(lambda f: None)
            except Exception as e:
                self.get_logger().warn(f'Error cancelling goal: {e}')

        self.get_logger().info('Waypoint mission cancelled.')
        return True

    def get_waypoint_status(self):
        """Return a JSON-serialisable snapshot of the waypoint queue state."""
        with self.lock:
            return {
                'status': self._wp_status,
                'current_index': self._wp_index,
                'total': self._wp_total,
                'waypoints': list(self.waypoint_queue),
                'loop_mode': self._wp_loop_mode,
                'loop_count': self._wp_loop_count,
                'current_loop': self._wp_current_loop,
                'dwell_time': self._wp_dwell_time,
                'is_holding': self._wp_is_holding,
                'hold_remaining': self._wp_hold_remaining
            }

    def _build_navigate_goal(self, wp: dict) -> NavigateToPose.Goal:
        """Build a NavigateToPose action goal from a waypoint dict."""
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(wp['x'])
        goal.pose.pose.position.y = float(wp['y'])
        goal.pose.pose.position.z = 0.0
        q = yaw_to_quaternion(float(wp.get('yaw', 0.0)))
        goal.pose.pose.orientation.x = q['x']
        goal.pose.pose.orientation.y = q['y']
        goal.pose.pose.orientation.z = q['z']
        goal.pose.pose.orientation.w = q['w']
        return goal

    def _waypoint_runner(self):
        """Thread target: drives the robot through every waypoint sequentially with loop & dwell support."""
        self.get_logger().info('Waypoint runner thread started.')

        # Wait for the action server to become available (up to 4 s)
        if not self._nav_action_client.wait_for_server(timeout_sec=4.0):
            self.get_logger().error(
                'navigate_to_pose action server not available. '
                'Is Nav2 running?'
            )
            with self.lock:
                self._wp_status = 'failed'
            return

        while True:
            # Grab next waypoint under lock
            with self.lock:
                if self._wp_status != 'running':
                    break
                if not self._wp_pending:
                    # Check if another loop is needed
                    should_loop = (self._wp_loop_mode == 'infinite') or (
                        self._wp_loop_mode == 'count' and self._wp_current_loop < self._wp_loop_count
                    )
                    if should_loop:
                        self._wp_current_loop += 1
                        self._wp_pending = [dict(wp) for wp in self.waypoint_queue]
                        self._wp_index = 0
                        self.get_logger().info(f'Cycle finished. Starting Loop #{self._wp_current_loop}...')
                        continue
                    else:
                        self._wp_status = 'succeeded'
                        self.get_logger().info('All waypoints and cycles reached! Mission succeeded.')
                        break

                wp = self._wp_pending.pop(0)
                current_idx = self._wp_index
                self._wp_index += 1

            label = wp.get('label', f'WP{current_idx + 1}')
            loop_tag = f" [Loop {self._wp_current_loop}/{self._wp_loop_count}]" if self._wp_loop_mode == 'count' else (f" [Loop {self._wp_current_loop} ∞]" if self._wp_loop_mode == 'infinite' else "")
            self.get_logger().info(
                f'Navigating to {label}{loop_tag}: x={wp["x"]:.2f}, y={wp["y"]:.2f}, '
                f'yaw={wp.get("yaw", 0.0):.2f} [{current_idx + 1}/{self._wp_total}]'
            )

            goal_msg = self._build_navigate_goal(wp)

            # Send goal (async, processed by ros_thread executor)
            send_future = self._nav_action_client.send_goal_async(
                goal_msg,
                feedback_callback=self._wp_feedback_callback
            )

            # Wait until goal is accepted or rejected (without blocking executor)
            start_time = time.time()
            while not send_future.done():
                with self.lock:
                    if self._wp_status == 'cancelled':
                        break
                if time.time() - start_time > 15.0:
                    break
                time.sleep(0.05)

            with self.lock:
                if self._wp_status == 'cancelled':
                    break

            if not send_future.done():
                self.get_logger().error(f'Goal send timeout for {label}.')
                with self.lock:
                    self._wp_status = 'failed'
                break

            goal_handle: ClientGoalHandle = send_future.result()

            if not goal_handle.accepted:
                self.get_logger().error(f'Goal rejected for {label}.')
                with self.lock:
                    self._wp_status = 'failed'
                break

            with self.lock:
                self._wp_current_goal = goal_handle

            # Wait for the goal to complete (no hard timeout — Nav2 manages this)
            result_future = goal_handle.get_result_async()
            while not result_future.done():
                with self.lock:
                    if self._wp_status == 'cancelled':
                        break
                time.sleep(0.1)

            with self.lock:
                if self._wp_status == 'cancelled':
                    self.get_logger().info(f'Mission cancelled while navigating to {label}.')
                    break

            result = result_future.result()
            if result.status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info(f'Reached {label} ✓')

                # Hold / Dwell at waypoint if requested
                dwell_sec = self._wp_dwell_time
                if dwell_sec > 0:
                    self.get_logger().info(f'Holding at {label} for {dwell_sec:.1f}s...')
                    with self.lock:
                        self._wp_is_holding = True
                        self._wp_hold_remaining = dwell_sec

                    dwell_start = time.time()
                    while time.time() - dwell_start < dwell_sec:
                        with self.lock:
                            if self._wp_status == 'cancelled':
                                break
                            self._wp_hold_remaining = round(max(0.0, dwell_sec - (time.time() - dwell_start)), 1)
                        time.sleep(0.1)

                    with self.lock:
                        self._wp_is_holding = False
                        self._wp_hold_remaining = 0.0

                    with self.lock:
                        if self._wp_status == 'cancelled':
                            break
            else:
                self.get_logger().warn(
                    f'Navigation to {label} failed with status {result.status}. Aborting mission.'
                )
                with self.lock:
                    self._wp_status = 'failed'
                break

        with self.lock:
            self._wp_current_goal = None
            self._wp_is_holding = False
            self._wp_hold_remaining = 0.0

        self.get_logger().info(f'Waypoint runner finished. Final status: {self._wp_status}')

    def _wp_feedback_callback(self, feedback_msg):
        """Receives progress feedback from navigate_to_pose (distance remaining)."""
        # We don't need to act on it, but it keeps the action "alive"
        pass
