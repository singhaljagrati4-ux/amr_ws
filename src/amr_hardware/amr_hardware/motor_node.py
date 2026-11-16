#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import serial
import time
import math
import json

class ArduinoSerialBridge(Node):
    def __init__(self):
        super().__init__('arduino_serial_bridge')
        
        # Robot physical parameters
        self.declare_parameter('port', '/dev/arduino')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('wheel_radius', 0.075)   # 75mm in meters
        self.declare_parameter('track_width', 0.33)     # Track width in meters
        self.declare_parameter('steps_per_rev', 1000)   # 1000 steps per revolution

        port = self.get_parameter('port').value
        baudrate = self.get_parameter('baudrate').value
        
        # Initialize Serial Communication with Arduino
        try:
            self.serial_conn = serial.Serial(port, baudrate, timeout=0.1)
            time.sleep(2)  # Allow Arduino auto-reset time
            self.get_logger().info(f"Connected to Arduino successfully on {port}")
        except Exception as e:
            self.get_logger().error(f"Failed to connect to serial port: {e}")
            self.serial_conn = None

        # Subscribe to standard ROS cmd_vel topic
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

    def cmd_vel_callback(self, msg):
        if not self.serial_conn or not self.serial_conn.is_open:
            return

        v = float(msg.linear.x)      # Forward/Backward speed (m/s)
        omega = float(msg.angular.z) # Turning speed (rad/s)
        
        r = float(self.get_parameter('wheel_radius').value)
        w = float(self.get_parameter('track_width').value)
        steps_per_rev = float(self.get_parameter('steps_per_rev').value)

        # Differential drive inverse kinematics for skid-steer
        v_left = v - (omega * w / 2.0)
        v_right = v + (omega * w / 2.0)

        # Convert wheel linear speed (m/s) to step frequency (steps/sec)
        # Formula: steps_sec = (v * steps_per_rev) / (2 * pi * radius)
        circumference = 2.0 * math.pi * r
        conversion_factor = steps_per_rev / circumference 
        
        left_steps_sec = int(round(v_left * conversion_factor))
        right_steps_sec = int(round(v_right * conversion_factor))

        # Format as a single integer-based packet: "M [left_steps] [right_steps]\n"
        # --- Directional if/else logic ---
        if left_steps_sec > 0 and right_steps_sec > 0:
            direction = "F"
            step_speed = int(round(abs(v) * conversion_factor))
        elif left_steps_sec > 0 and right_steps_sec < 0:
            direction = "R"
            step_speed = int(round(abs(v_right) * conversion_factor))
        elif left_steps_sec < 0 and right_steps_sec > 0:
            direction = "L"
            step_speed = int(round(abs(v_left) * conversion_factor))
        elif left_steps_sec < 0 and right_steps_sec < 0:
            direction = "B"
            step_speed = int(round(abs(v) * conversion_factor))
        else:
            direction = "F"
            step_speed = 0


        # Construct JSON payload dictionary
        command_dict = {
            "step/sec": step_speed,
            "dir": direction
        }

        # Convert dictionary to JSON string with a newline terminator
        cmd_packet = json.dumps(command_dict) + "\n"

        self.get_logger().info(f"Sending: {cmd_packet.strip()}")
        # Format as a serial packet containing speeds and the evaluated direction string
        cmd_packet = f"M {left_steps_sec} {right_steps_sec} {direction}\n"    


        # Send over USB Serial to Arduino
        try:
            self.serial_conn.write(cmd_packet.encode('utf-8'))
        except Exception as e:
            self.get_logger().error(f"Serial write failed: {e}")

    def destroy_node(self):
        if self.serial_conn and self.serial_conn.is_open:
            self.serial_conn.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    bridge = ArduinoSerialBridge()
    try:
        rclpy.spin(bridge)
    except KeyboardInterrupt:
        pass
    finally:
        bridge.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
