import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rclpy.action import ActionClient
from rclpy.action.client import ClientGoalHandle

from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from nav2_msgs.action import NavigateToPose
from sensor_msgs.msg import Image, NavSatFix
from std_msgs.msg import String
from action_msgs.msg import GoalStatus
import json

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
    def __init__(self, config):
        super().__init__('amr_web_gui_node')
        self.config = config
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
            'driving_enabled': True,
            'last_teensy_time': 0
        }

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

        # Path State
        self.planned_path = []

        # Video State
        self.latest_jpeg = None
        self._generate_placeholder_frame("Waiting for camera stream...")

        # Watchdog for teleoperation
        self.last_cmd_vel_time = 0.0
        self.target_linear = 0.0
        self.target_angular = 0.0
        self.timeout_sec = float(self.config.get('cmd_vel_timeout_sec', 0.5))

        # Waypoint Queue State
        # Each waypoint: {'x': float, 'y': float, 'yaw': float, 'label': str}
        self.waypoint_queue = []          # Full ordered list (read-only snapshot)
        self._wp_pending = []             # Internal mutable queue being executed
        self._wp_index = 0                # Index of current waypoint being navigated
        self._wp_total = 0                # Total waypoints in the current mission
        self._wp_status = 'idle'          # 'idle' | 'running' | 'paused' | 'succeeded' | 'failed' | 'cancelled'
        self._wp_current_goal: ClientGoalHandle | None = None
        self._nav_action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._wp_thread: threading.Thread | None = None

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

        # Publishers
        self.cmd_vel_pub = self.create_publisher(
            Twist,
            self.config.get('cmd_vel_topic', '/cmd_vel'),
            10
        )
        self.initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped,
            '/initialpose',
            10
        )
        self.goal_pose_pub = self.create_publisher(
            PoseStamped,
            '/goal_pose',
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

        # 10Hz watchdog timer for velocity auto-stop
        self.watchdog_timer = self.create_timer(0.1, self.watchdog_check)
        self.get_logger().info("AMR Web GUI ROS Bridge Node initialized successfully.")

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
                self.latest_jpeg = jpeg.tobytes()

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
            if not self.telemetry['has_amcl_pose']:
                self.telemetry['map_x'] = self.telemetry['odom_x']
                self.telemetry['map_y'] = self.telemetry['odom_y']
                self.telemetry['map_yaw'] = self.telemetry['odom_yaw']

    def amcl_pose_callback(self, msg: PoseWithCovarianceStamped):
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        yaw = quaternion_to_yaw(ori.x, ori.y, ori.z, ori.w)

        with self.lock:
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
                self.map_data['has_map'] = True
                self.map_data['width'] = width
                self.map_data['height'] = height
                self.map_data['resolution'] = resolution
                self.map_data['origin_x'] = origin_x
                self.map_data['origin_y'] = origin_y
                self.map_data['png_base64'] = png_b64
                self.map_data['timestamp'] = time.time()
                self.telemetry['last_map_time'] = time.time()

    def plan_callback(self, msg: Path):
        points = []
        for p in msg.poses:
            points.append({
                'x': round(p.pose.position.x, 3),
                'y': round(p.pose.position.y, 3)
            })
        with self.lock:
            self.planned_path = points

    def teensy_status_callback(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self.lock:
                self.telemetry['teensy_em'] = data.get('EM', 0)
                self.telemetry['teensy_alm1'] = data.get('ALM1', 0)
                self.telemetry['teensy_alm2'] = data.get('ALM2', 0)
                self.telemetry['teensy_alm3'] = data.get('ALM3', 0)
                self.telemetry['teensy_alm4'] = data.get('ALM4', 0)
                self.telemetry['hardware_fault'] = not data.get('driving_enabled', True)
                self.telemetry['active_alarms'] = data.get('active_alarms', [])
                self.telemetry['driving_enabled'] = data.get('driving_enabled', True)
                self.telemetry['last_teensy_time'] = time.time()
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
        """Instantly stops robot velocity."""
        msg = Twist()
        msg.linear.x = 0.0
        msg.angular.z = 0.0
        self.cmd_vel_pub.publish(msg)
        with self.lock:
            self.target_linear = 0.0
            self.target_angular = 0.0
            self.last_cmd_vel_time = time.time()
            self.planned_path = []

    def set_initial_pose(self, x, y, yaw):
        """Publishes 2D Pose Estimate to /initialpose for AMCL."""
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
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

        self.initial_pose_pub.publish(msg)
        self.get_logger().info(f"Published /initialpose: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}")

    def set_nav_goal(self, x, y, yaw):
        """Publishes Nav2 Goal Pose to /goal_pose."""
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = 0.0

        q = yaw_to_quaternion(float(yaw))
        msg.pose.orientation.x = q['x']
        msg.pose.orientation.y = q['y']
        msg.pose.orientation.z = q['z']
        msg.pose.orientation.w = q['w']

        self.goal_pose_pub.publish(msg)
        self.get_logger().info(f"Published /goal_pose: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}")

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
            # Check camera freshness
            cam_active = (time.time() - self.telemetry['last_camera_time']) < 2.0
            data['camera_active'] = cam_active
            # Check odom freshness
            odom_active = (time.time() - self.telemetry['last_odom_time']) < 2.0
            data['odom_active'] = odom_active
            return data

    def get_map_snapshot(self):
        with self.lock:
            return dict(self.map_data)

    def get_path_snapshot(self):
        with self.lock:
            return list(self.planned_path)

    def get_jpeg_frame(self):
        with self.lock:
            if self.latest_jpeg:
                return self.latest_jpeg
        # Fallback placeholder
        self._generate_placeholder_frame("Camera offline")
        return self.latest_jpeg

    # -------------------------------------------------------------------------
    # Waypoint Queue / Multi-Goal Navigation
    # -------------------------------------------------------------------------

    def start_waypoint_mission(self, waypoints: list):
        """
        Start a sequential waypoint mission.

        Parameters
        ----------
        waypoints : list of dict  — each with keys 'x', 'y', 'yaw', (optional) 'label'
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
            self._wp_current_goal = None

        self.get_logger().info(f'Starting waypoint mission with {len(waypoints)} goals.')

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
            handle = self._wp_current_goal

        if handle is not None:
            try:
                # Cancel the active Nav2 goal
                cancel_future = handle.cancel_goal_async()
                # Give it a moment; we don't block waiting for it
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
        """Thread target: drives the robot through every waypoint sequentially."""
        self.get_logger().info('Waypoint runner thread started.')

        # Wait for the action server to become available (up to 10 s)
        if not self._nav_action_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error(
                'navigate_to_pose action server not available after 10 s. '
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
                    self._wp_status = 'succeeded'
                    self.get_logger().info('All waypoints reached! Mission succeeded.')
                    break
                wp = self._wp_pending.pop(0)
                current_idx = self._wp_index
                self._wp_index += 1

            label = wp.get('label', f'WP{current_idx + 1}')
            self.get_logger().info(
                f'Navigating to {label}: x={wp["x"]:.2f}, y={wp["y"]:.2f}, '
                f'yaw={wp.get("yaw", 0.0):.2f} '
                f'[{current_idx + 1}/{self._wp_total}]'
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
            else:
                self.get_logger().warn(
                    f'Navigation to {label} failed with status {result.status}. Aborting mission.'
                )
                with self.lock:
                    self._wp_status = 'failed'
                break

        with self.lock:
            self._wp_current_goal = None

        self.get_logger().info(f'Waypoint runner finished. Final status: {self._wp_status}')

    def _wp_feedback_callback(self, feedback_msg):
        """Receives progress feedback from navigate_to_pose (distance remaining)."""
        # We don't need to act on it, but it keeps the action "alive"
        pass
