#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import time

class MoveOneMeter(Node):
    def __init__(self):
        super().__init__('move_one_meter_node')
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # Parameters for the test
        self.linear_speed = 0.2  # meters per second
        self.target_distance = 1.0  # meters
        self.duration = self.target_distance / self.linear_speed
        
        self.get_logger().info(f'Starting 1-meter test at {self.linear_speed} m/s for {self.duration} seconds.')
        self.execute_test()

    def execute_test(self):
        twist = Twist()
        
        # Give ROS time to establish subscriber connection
        time.sleep(1.0)

        # 1. Move Forward
        twist.linear.x = self.linear_speed
        twist.angular.z = 0.0
        
        start_time = time.time()
        rate = self.create_rate(20) # 20 Hz publishing rate
        
        while time.time() - start_time < self.duration:
            self.publisher_.publish(twist)
            rate.sleep()

        # 2. Stop the Robot
        twist.linear.x = 0.0
        self.publisher_.publish(twist)
        self.get_logger().info('1-meter test complete. Robot stopped.')

def main(args=None):
    rclpy.init(args=args)
    node = MoveOneMeter()
    rclpy.shutdown()

if __name__ == '__main__':
    main()