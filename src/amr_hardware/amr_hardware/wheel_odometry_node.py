#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, Imu
from tf2_ros import TransformBroadcaster

class WheelOdometryNode(Node):
    def __init__(self):
        super().__init__('wheel_odometry_node')
        
        # Declare parameters
        self.declare_parameter('wheel_radius', 0.075) # Wheel radius in meters
        self.declare_parameter('track_width', 0.30) # 300mm (30cm) track width matching your chassis
        self.declare_parameter('publish_tf', True) # Set false when EKF is used to broadcast odom -> base_footprint
        self.declare_parameter('velocity_topic', '/actual_vel') # Use /actual_vel from motor bridge, or /cmd_vel for raw
        self.declare_parameter('use_imu', True) # Fuse physical IMU gyroscope for skid-free yaw heading
        self.declare_parameter('imu_topic', '/witmotion/imu')

        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        self.track_width = float(self.get_parameter('track_width').value)
        raw_publish_tf = self.get_parameter('publish_tf').value
        if isinstance(raw_publish_tf, str):
            self.publish_tf = raw_publish_tf.lower() in ('true', '1', 'yes')
        else:
            self.publish_tf = bool(raw_publish_tf)
        velocity_topic = str(self.get_parameter('velocity_topic').value)
        self.use_imu = bool(self.get_parameter('use_imu').value)
        self.imu_topic = str(self.get_parameter('imu_topic').value)
        
        # Robot pose state
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        
        # Wheel joint rotation angles (radians)
        self.left_wheel_pos = 0.0
        self.right_wheel_pos = 0.0
        
        self.linear_vel = 0.0
        self.angular_vel = 0.0
        self.effective_angular_vel = 0.0

        # IMU state tracking & online stationary gyro zero-bias calibration
        self.imu_angular_vel = 0.0
        self.imu_gyro_bias = 0.0
        self._gyro_bias_alpha = 0.02
        self.last_imu_time = self.get_clock().now()
        self.has_imu = False
        
        # Timing
        self.last_time = self.get_clock().now()
        self.last_cmd_time = self.get_clock().now()
        self.last_fastlio_time = None
        self._yielding_tf_to_fastlio = False
        
        # Subscribe to the ACTUAL velocity published by motor_bridge_node
        self.subscription = self.create_subscription(
            Twist,
            velocity_topic,
            self.cmd_vel_callback,
            10
        )

        # Monitor FAST-LIO2 /Odometry so we yield odom -> base_footprint TF during 3D mapping
        self.fastlio_odom_sub = self.create_subscription(
            Odometry,
            '/Odometry',
            self.fastlio_odom_callback,
            10
        )

        # Subscribe to Witmotion IMU for real-time gyro yaw rate
        if self.use_imu:
            self.imu_sub = self.create_subscription(
                Imu,
                self.imu_topic,
                self.imu_callback,
                10
            )
            self.get_logger().info(f"IMU Gyro Yaw Fusion enabled. Subscribing to '{self.imu_topic}'")
        
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # Timer for publishing odometry at 50Hz
        self.timer = self.create_timer(0.02, self.update_odometry)
        
        self.get_logger().info(f"Wheel Odometry Node Initialized. Listening on '{velocity_topic}'")

    def fastlio_odom_callback(self, msg: Odometry):
        self.last_fastlio_time = self.get_clock().now()

    def imu_callback(self, msg: Imu):
        # Physical Z-axis angular velocity from Witmotion 9-axis gyroscope (rad/s)
        self.imu_angular_vel = msg.angular_velocity.z
        self.last_imu_time = self.get_clock().now()
        self.has_imu = True

    def cmd_vel_callback(self, msg: Twist):
        # Store incoming linear and angular velocities
        self.linear_vel = msg.linear.x
        self.angular_vel = msg.angular.z
        self.last_cmd_time = self.get_clock().now()

    def update_odometry(self):
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9
        self.last_time = current_time
        
        if dt == 0.0:
            return

        # Watchdog: If no velocity command received for > 0.50s, zero out command velocities
        time_since_cmd = (current_time - self.last_cmd_time).nanoseconds / 1e9
        if time_since_cmd > 0.50:
            self.linear_vel = 0.0
            self.angular_vel = 0.0

        # Determine effective angular velocity:
        # If IMU is active (data received within last 0.5s), use bias-corrected gyro measurement
        # to eliminate skid-steer scrub error without accumulating static gyro drift!
        time_since_imu = (current_time - self.last_imu_time).nanoseconds / 1e9
        is_commanded_stop = (abs(self.linear_vel) < 0.005 and abs(self.angular_vel) < 0.01)
        if self.use_imu and self.has_imu and time_since_imu < 0.5:
            corrected_gyro = self.imu_angular_vel - self.imu_gyro_bias
            if abs(corrected_gyro) >= 0.025:
                # Always integrate real physical rotation detected by IMU, even if /actual_vel
                # temporarily reports 0 during motor stall recovery or DIR-inversion events.
                self.effective_angular_vel = corrected_gyro
            elif is_commanded_stop:
                # Slowly track stationary zero-rate bias only when both commanded stopped and gyro is quiet
                if abs(self.imu_angular_vel) < 0.08:
                    self.imu_gyro_bias = (
                        (1.0 - self._gyro_bias_alpha) * self.imu_gyro_bias
                        + self._gyro_bias_alpha * self.imu_angular_vel
                    )
                self.effective_angular_vel = 0.0
            else:
                # Suppress sub-noise micro-drift (< ~0.3 deg/s) while driving straight
                self.effective_angular_vel = 0.0 if abs(corrected_gyro) < 0.005 else corrected_gyro
        else:
            self.effective_angular_vel = self.angular_vel

        # Dead reckoning integration: linear from wheel commands, angular from physical IMU gyro
        delta_linear = self.linear_vel * dt
        delta_theta = self.effective_angular_vel * dt

        # Update pose (midpoint integration improves accuracy on turns; keep theta normalized)
        mid_theta = self.theta + 0.5 * delta_theta
        self.x += delta_linear * math.cos(mid_theta)
        self.y += delta_linear * math.sin(mid_theta)
        self.theta = math.atan2(math.sin(self.theta + delta_theta), math.cos(self.theta + delta_theta))
        
        # Calculate wheel rotation speeds and integrate angles for RViz visual rotation
        v_left = self.linear_vel - (self.effective_angular_vel * self.track_width / 2.0)
        v_right = self.linear_vel + (self.effective_angular_vel * self.track_width / 2.0)
        omega_left = v_left / self.wheel_radius if self.wheel_radius > 0 else 0.0
        omega_right = v_right / self.wheel_radius if self.wheel_radius > 0 else 0.0
        self.left_wheel_pos = (self.left_wheel_pos + omega_left * dt) % (2.0 * math.pi)
        self.right_wheel_pos = (self.right_wheel_pos + omega_right * dt) % (2.0 * math.pi)

        # Publish JointState for wheel links to visually spin in RViz
        joint_state = JointState()
        joint_state.header.stamp = current_time.to_msg()
        joint_state.name = [
            'front_left_wheel_joint',
            'front_right_wheel_joint',
            'rear_left_wheel_joint',
            'rear_right_wheel_joint'
        ]
        joint_state.position = [
            self.left_wheel_pos,
            self.right_wheel_pos,
            self.left_wheel_pos,
            self.right_wheel_pos
        ]
        joint_state.velocity = [
            omega_left,
            omega_right,
            omega_left,
            omega_right
        ]
        self.joint_pub.publish(joint_state)
        
        # Convert theta to quaternion for orientation
        q_x = 0.0
        q_y = 0.0
        q_z = math.sin(self.theta / 2.0)
        q_w = math.cos(self.theta / 2.0)

        # 1. Publish TF Transform (odom -> base_footprint) only if enabled and FAST-LIO is not active
        fastlio_active = (
            self.last_fastlio_time is not None and
            (current_time - self.last_fastlio_time).nanoseconds / 1e9 < 1.0
        )
        if fastlio_active != self._yielding_tf_to_fastlio:
            self._yielding_tf_to_fastlio = fastlio_active
            if fastlio_active:
                self.get_logger().info("FAST-LIO /Odometry active: yielding odom -> base_footprint TF to FAST-LIO.")
            else:
                self.get_logger().info("FAST-LIO /Odometry stopped: resuming odom -> base_footprint TF broadcast.")

        if self.publish_tf and not fastlio_active:
            t = TransformStamped()
            t.header.stamp = current_time.to_msg()
            t.header.frame_id = 'odom'
            t.child_frame_id = 'base_footprint'
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.translation.z = 0.0
            t.transform.rotation.x = q_x
            t.transform.rotation.y = q_y
            t.transform.rotation.z = q_z
            t.transform.rotation.w = q_w
            self.tf_broadcaster.sendTransform(t)

        # 2. Publish Odometry Message
        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = q_x
        odom.pose.pose.orientation.y = q_y
        odom.pose.pose.orientation.z = q_z
        odom.pose.pose.orientation.w = q_w
        
        # Diagonal covariances for downstream filters (EKF / AMCL / Nav2)
        odom.pose.covariance = [
            0.001, 0.0,   0.0,   0.0,   0.0,   0.0,
            0.0,   0.001, 0.0,   0.0,   0.0,   0.0,
            0.0,   0.0,   1e6,   0.0,   0.0,   0.0,
            0.0,   0.0,   0.0,   1e6,   0.0,   0.0,
            0.0,   0.0,   0.0,   0.0,   1e6,   0.0,
            0.0,   0.0,   0.0,   0.0,   0.0,   0.03
        ]

        odom.twist.twist.linear.x = self.linear_vel
        odom.twist.twist.angular.z = self.effective_angular_vel
        odom.twist.covariance = [
            0.001, 0.0,   0.0,   0.0,   0.0,   0.0,
            0.0,   0.001, 0.0,   0.0,   0.0,   0.0,
            0.0,   0.0,   1e6,   0.0,   0.0,   0.0,
            0.0,   0.0,   0.0,   1e6,   0.0,   0.0,
            0.0,   0.0,   0.0,   0.0,   1e6,   0.0,
            0.0,   0.0,   0.0,   0.0,   0.0,   0.03
        ]
        
        self.odom_pub.publish(odom)

def main(args=None):
    rclpy.init(args=args)
    node = WheelOdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass

if __name__ == '__main__':
    main()