#!/usr/bin/env python3
"""
Smooth Keyboard Teleop Node with Acceleration/Deceleration Ramping
and Skid-Steer Direction-Switching Protection for AMR.
Publishes geometry_msgs/msg/Twist to /cmd_vel.
"""

import sys
import select
import termios
import tty
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

BANNER = """
--------------------------------------------------
4-Wheel Skid-Steer AMR Jerk-Free Teleop Controller
--------------------------------------------------
Moving around:
        w
   a    s    d
        x

w / x : Smooth Accelerate Forward / Backward
a / d : Smooth Turn Left / Turn Right (In-place)
s     : Smooth Decelerate to 0
space : Safe Soft STOP

Speed limit adjustments:
q / z : Increase / decrease max linear speed by 10%
e / c : Increase / decrease max angular speed by 10%

Press Ctrl-C or 'k' to quit.
--------------------------------------------------
"""

KEY_MAPPINGS = {
    # key: (linear_dir, angular_dir)
    'w': (1.0, 0.0),    # Forward
    'x': (-1.0, 0.0),   # Reverse
    'a': (0.0, 1.0),    # Skid turn left
    'd': (0.0, -1.0),   # Skid turn right
    's': (0.0, 0.0),    # Smooth stop
}

SPEED_MAPPINGS = {
    'q': (1.1, 1.0),
    'z': (0.9, 1.0),
    'e': (1.0, 1.1),
    'c': (1.0, 0.9),
}

def get_key(settings, timeout=0.05):
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], timeout)
    if rlist:
        key = sys.stdin.read(1)
    else:
        key = ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


class SmoothSkidSteerTeleop(Node):
    def __init__(self):
        super().__init__('skid_steer_teleop')

        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('max_linear_speed', 0.22)    # m/s (safe, smooth speed)
        self.declare_parameter('max_angular_speed', 0.40)   # rad/s (gentle turning rate)
        self.declare_parameter('linear_accel', 0.25)        # m/s^2 (smooth, responsive acceleration)
        self.declare_parameter('linear_decel', 0.50)        # m/s^2 (crisp, safe deceleration to stop)
        self.declare_parameter('angular_accel', 0.50)       # rad/s^2 (smooth turning acceleration)
        self.declare_parameter('angular_decel', 0.80)       # rad/s^2 (turning deceleration)
        self.declare_parameter('publish_rate', 20.0)        # 20 Hz loop rate

        topic = self.get_parameter('cmd_vel_topic').value
        self.max_linear = float(self.get_parameter('max_linear_speed').value)
        self.max_angular = float(self.get_parameter('max_angular_speed').value)
        self.linear_accel = float(self.get_parameter('linear_accel').value)
        self.linear_decel = float(self.get_parameter('linear_decel').value)
        self.angular_accel = float(self.get_parameter('angular_accel').value)
        self.angular_decel = float(self.get_parameter('angular_decel').value)
        self.publish_rate = float(self.get_parameter('publish_rate').value)

        self.pub = self.create_publisher(Twist, topic, 10)

        # Targets requested by user keys
        self.target_linear = 0.0
        self.target_angular = 0.0

        # Current smoothly ramped velocities
        self.current_linear = 0.0
        self.current_angular = 0.0

        # Periodic timer for smooth acceleration ramping and publishing
        self.dt = 1.0 / self.publish_rate
        self.timer = self.create_timer(self.dt, self.ramp_and_publish)
        self.get_logger().info(f"Jerk-Free Skid-Steer Teleop started on {topic}")

    def set_target(self, lin_dir, ang_dir):
        # Prevent simultaneous cross-axis jerk:
        # If user commands a turn while moving forward/backward,
        # set target_linear to 0 so the robot decelerates smoothly before turning.
        self.target_linear = lin_dir * self.max_linear
        self.target_angular = ang_dir * self.max_angular

    def soft_stop(self):
        """Smoothly stops the robot without mechanical shock."""
        self.target_linear = 0.0
        self.target_angular = 0.0

    def ramp_and_publish(self):
        # 1. Zero-Crossing & Direction-Switch Protection:
        # If moving forward and commanded to turn, finish decelerating linear velocity first
        if self.target_angular != 0.0 and abs(self.current_linear) > 0.02:
            # First bring linear speed down before rotating to avoid violent torque flips
            eff_linear_accel = self.linear_decel
            if self.current_linear > 0:
                self.current_linear = max(0.0, self.current_linear - eff_linear_accel * self.dt)
            else:
                self.current_linear = min(0.0, self.current_linear + eff_linear_accel * self.dt)
            # Hold angular at current until linear settles
            max_ang_step = self.angular_decel * self.dt
            if self.current_angular > 0:
                self.current_angular = max(0.0, self.current_angular - max_ang_step)
            elif self.current_angular < 0:
                self.current_angular = min(0.0, self.current_angular + max_ang_step)
        else:
            # Linear acceleration vs deceleration
            is_decelerating_linear = (
                (self.target_linear == 0.0 and self.current_linear != 0.0) or
                (self.target_linear > 0.0 and self.current_linear > self.target_linear) or
                (self.target_linear < 0.0 and self.current_linear < self.target_linear)
            )
            lin_rate = self.linear_decel if is_decelerating_linear else self.linear_accel
            max_lin_step = lin_rate * self.dt

            if self.target_linear > self.current_linear:
                self.current_linear = min(self.target_linear, self.current_linear + max_lin_step)
            elif self.target_linear < self.current_linear:
                self.current_linear = max(self.target_linear, self.current_linear - max_lin_step)

            # Angular acceleration vs deceleration
            is_decelerating_angular = (
                (self.target_angular == 0.0 and self.current_angular != 0.0) or
                (self.target_angular > 0.0 and self.current_angular > self.target_angular) or
                (self.target_angular < 0.0 and self.current_angular < self.target_angular)
            )
            ang_rate = self.angular_decel if is_decelerating_angular else self.angular_accel
            max_ang_step = ang_rate * self.dt

            if self.target_angular > self.current_angular:
                self.current_angular = min(self.target_angular, self.current_angular + max_ang_step)
            elif self.target_angular < self.current_angular:
                self.current_angular = max(self.target_angular, self.current_angular - max_ang_step)

        # Snap very small residual speeds to true 0
        if abs(self.current_linear) < 0.008:
            self.current_linear = 0.0
        if abs(self.current_angular) < 0.01:
            self.current_angular = 0.0

        # Publish Twist
        twist = Twist()
        twist.linear.x = float(self.current_linear)
        twist.angular.z = float(self.current_angular)
        self.pub.publish(twist)

    def print_status(self):
        sys.stdout.write(
            f"\rTarget: [v: {self.target_linear:+.2f} m/s, ω: {self.target_angular:+.2f} rad/s] | "
            f"Ramped: [v: {self.current_linear:+.2f} m/s, ω: {self.current_angular:+.2f} rad/s]   "
        )
        sys.stdout.flush()


def main(args=None):
    rclpy.init(args=args)
    node = SmoothSkidSteerTeleop()

    settings = termios.tcgetattr(sys.stdin)
    print(BANNER)
    node.print_status()

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            key = get_key(settings, timeout=0.04)
            node.print_status()

            if not key:
                continue

            if key in KEY_MAPPINGS:
                lin_dir, ang_dir = KEY_MAPPINGS[key]
                node.set_target(lin_dir, ang_dir)
            elif key == ' ':
                node.soft_stop()
            elif key in SPEED_MAPPINGS:
                lin_scale, ang_scale = SPEED_MAPPINGS[key]
                node.max_linear = max(0.05, round(node.max_linear * lin_scale, 3))
                node.max_angular = max(0.10, round(node.max_angular * ang_scale, 3))
                if node.target_linear != 0.0:
                    node.target_linear = (1.0 if node.target_linear > 0 else -1.0) * node.max_linear
                if node.target_angular != 0.0:
                    node.target_angular = (1.0 if node.target_angular > 0 else -1.0) * node.max_angular
            elif key in ('\x03', 'k', 'K'):  # Ctrl+C or 'k'
                break

    except Exception as e:
        print(f"\nError: {e}")
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.soft_stop()
        # Publish final zero
        zero_twist = Twist()
        node.pub.publish(zero_twist)
        node.destroy_node()
        rclpy.shutdown()
        print("\nTeleop terminated safely.")


if __name__ == '__main__':
    main()
