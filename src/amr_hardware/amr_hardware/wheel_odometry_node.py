#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster

class WheelOdometryNode(Node):
    def __init__(self):
        super().__init__('wheel_odometry_node')
        
        # Declare parameters
        self.declare_parameter('track_width', 0.30) # 300mm (30cm) track width matching your chassis
        self.declare_parameter('publish_tf', True) # Set false when EKF is used to broadcast odom -> base_footprint
        self.declare_parameter('velocity_topic', '/actual_vel') # Use /actual_vel from motor bridge, or /cmd_vel for raw
        self.track_width = float(self.get_parameter('track_width').value)
        raw_publish_tf = self.get_parameter('publish_tf').value
        if isinstance(raw_publish_tf, str):
            self.publish_tf = raw_publish_tf.lower() in ('true', '1', 'yes')
        else:
            self.publish_tf = bool(raw_publish_tf)
        velocity_topic = str(self.get_parameter('velocity_topic').value)
        
        # Robot pose state
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        
        self.linear_vel = 0.0
        self.angular_vel = 0.0
        
        # Timing
        self.last_time = self.get_clock().now()
        self.last_cmd_time = self.get_clock().now()
        
        # Subscribe to the ACTUAL velocity published by motor_bridge_node
        # This reflects what the Arduino really executes after direction simplification,
        # not the raw cmd_vel which may contain arcs that get collapsed to straight lines.
        self.subscription = self.create_subscription(
            Twist,
            velocity_topic,
            self.cmd_vel_callback,
            10
        )
        
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # Timer for publishing odometry at 50Hz
        self.timer = self.create_timer(0.02, self.update_odometry)
        
        self.get_logger().info(f"Wheel Odometry Node Initialized. Listening on '{velocity_topic}'")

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

        # Watchdog: If no velocity command received for > 0.20s, zero out velocities immediately
        time_since_cmd = (current_time - self.last_cmd_time).nanoseconds / 1e9
        if time_since_cmd > 0.20:
            self.linear_vel = 0.0
            self.angular_vel = 0.0

        # Dead reckoning integration based on velocity commands (or encoder feedback later)
        delta_linear = self.linear_vel * dt
        delta_theta = self.angular_vel * dt
        
        # Update pose
        self.x += delta_linear * math.cos(self.theta)
        self.y += delta_linear * math.sin(self.theta)
        self.theta += delta_theta
        
        # Convert theta to quaternion for orientation
        q_x = 0.0
        q_y = 0.0
        q_z = math.sin(self.theta / 2.0)
        q_w = math.cos(self.theta / 2.0)

        # 1. Publish TF Transform (odom -> base_footprint) only if enabled
        if self.publish_tf:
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
        odom.twist.twist.angular.z = self.angular_vel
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