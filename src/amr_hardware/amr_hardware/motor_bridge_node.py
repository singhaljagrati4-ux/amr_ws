#!/usr/bin/env python3
"""
ROS 2 Serial Bridge for Teensy / Arduino Motor Controller.
Translates /cmd_vel to discrete motion packets for the Teensy motor driver,
publishes real-time /actual_vel for odometry, reads motor RPS telemetry (LM, RM),
and enforces a strict Hardware Safety Interlock based on Teensy feedback:
  - EM: 1 = Emergency button pressed & driver power off (0 = driver ON)
  - ALM1, ALM2, ALM3, ALM4: 1 = Alarm triggered on driver 1..4 (0 = No alarm)
Whenever emergency or any driver alarm is active, motor driving is strictly blocked,
speed is forced to zero, stop command is sent immediately, and diagnostics are published.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import serial
import time
import math
import json
import threading


class ArduinoSerialBridge(Node):
    def __init__(self):
        super().__init__('arduino_serial_bridge')
        
        # Robot physical parameters & Serial settings
        self.declare_parameter('port', '/dev/arduino')
        self.declare_parameter('baudrate', 115200)      # Default 115200 baud
        self.declare_parameter('wheel_radius', 0.07547) # Calibrated effective wheel radius: 75.47mm (exact 80cm real = 80cm RViz)
        self.declare_parameter('track_width', 0.30)     # Physical track width: 300mm (30cm)
        self.declare_parameter('skid_factor', 1.40)     # Calibrated skid-steer multiplier for exact turning angles
        self.declare_parameter('steps_per_rev', 1000)   # 1000 steps per revolution
        self.declare_parameter('send_rate_hz', 1.0)     # 1 Hz keepalive rate to Arduino/Teensy

        port = self.get_parameter('port').value
        baudrate = self.get_parameter('baudrate').value
        self.send_rate_hz = float(self.get_parameter('send_rate_hz').value)
        
        # State tracking for command throttling and jerk prevention
        self.last_sent_dir = "F"
        self.last_sent_step_speed = 0
        self.last_sent_time = 0.0

        # Current command direction to infer feedback signs if Teensy values are unsigned
        self.current_cmd_dir = "F"
        self.serial_lock = threading.Lock()
        self.running = True
        self.serial_conn = None

        # Safety & Hardware Interlock Tracking (Teensy Feedback)
        # EM: 1 = Emergency stop button pressed / driver power OFF, 0 = Driver ON
        # ALM1..4: 1 = Driver alarm triggered, 0 = No alarm
        self.state_lock = threading.Lock()
        self.emergency_stop_active = False
        self.driver_alarms = {'ALM1': 0, 'ALM2': 0, 'ALM3': 0, 'ALM4': 0}
        self.has_active_fault = False
        self.last_fault_warn_time = 0.0

        # Subscribe to standard ROS cmd_vel topic
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # Publisher for the ACTUAL velocity for Odometry (zero-latency real-time)
        self.actual_vel_pub = self.create_publisher(Twist, '/actual_vel', 10)
        # Publisher for raw Teensy feedback (diagnostic / telemetry at ~1 Hz)
        self.raw_feedback_pub = self.create_publisher(Twist, '/arduino/raw_feedback', 10)

        # Dedicated Safety & Telemetry Publishers for Teensy status
        self.emergency_pub = self.create_publisher(Bool, '/teensy/emergency', 10)
        self.driver_alarm_pub = self.create_publisher(Bool, '/teensy/driver_alarm', 10)
        self.hardware_status_pub = self.create_publisher(String, '/teensy/status', 10)
        self.diagnostics_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)

        # Connect initial serial port
        self.connect_serial()

        # Background thread to continuously read serial feedback from Teensy & auto-reconnect
        self.read_thread = threading.Thread(target=self.read_serial_feedback_loop, daemon=True)
        self.read_thread.start()

    def connect_serial(self):
        """Attempts to open the serial port cleanly."""
        port = self.get_parameter('port').value
        baudrate = self.get_parameter('baudrate').value
        try:
            with self.serial_lock:
                if self.serial_conn:
                    try:
                        self.serial_conn.close()
                    except Exception:
                        pass
                self.serial_conn = serial.Serial(port, baudrate, timeout=0.1)
            self.get_logger().info(f"Connected to Teensy/Arduino controller on {port} at {baudrate} baud")
            return True
        except Exception:
            self.serial_conn = None
            return False

    def handle_serial_disconnect(self, err_msg=""):
        """Safely closes dead port and marks for reconnection."""
        with self.serial_lock:
            if self.serial_conn:
                try:
                    self.serial_conn.close()
                except Exception:
                    pass
                self.serial_conn = None
        self.get_logger().warn(f"Serial connection lost ({err_msg}). Reconnecting in background...")

    def send_stop_command(self):
        """Immediately transmits a zero-speed stop command packet to Teensy."""
        if not self.serial_conn or not self.serial_conn.is_open:
            return
        stop_packet = json.dumps({"step/sec": 0, "dir": self.last_sent_dir}) + "\n"
        try:
            with self.serial_lock:
                self.serial_conn.write(stop_packet.encode('utf-8'))
            self.last_sent_step_speed = 0
            self.last_sent_time = time.time()
        except (serial.SerialException, OSError) as e:
            self.handle_serial_disconnect(f"write stop error: {e}")
        except Exception as e:
            self.get_logger().error(f"Failed to transmit stop command: {e}")

    def cmd_vel_callback(self, msg):
        # 1. Hardware Interlock Check: Emergency Stop or Driver Alarm Active?
        with self.state_lock:
            fault_active = self.has_active_fault
            em_active = self.emergency_stop_active
            active_alms = [k for k, v in self.driver_alarms.items() if v]

        if fault_active:
            # SAFETY INTERLOCK ENGAGED: Motors must NOT drive!
            # Zero out actual velocity published for RViz and wheel odometry
            actual_vel_msg = Twist()
            actual_vel_msg.linear.x = 0.0
            actual_vel_msg.angular.z = 0.0
            self.actual_vel_pub.publish(actual_vel_msg)

            # If robot was moving or previously sent non-zero speed, force stop command
            if self.last_sent_step_speed > 0:
                self.send_stop_command()

            # Throttled warning log (every 2.0s)
            now = time.time()
            if now - self.last_fault_warn_time >= 2.0:
                self.last_fault_warn_time = now
                fault_reasons = []
                if em_active:
                    fault_reasons.append("EMERGENCY BUTTON PRESSED (Driver Power OFF)")
                if active_alms:
                    fault_reasons.append(f"Driver Alarms: {', '.join(active_alms)}")
                self.get_logger().warn(
                    f"⛔ Cannot drive motors! Teensy Safety Interlock Active: {'; '.join(fault_reasons)}. Ignoring cmd_vel."
                )
            return

        # 2. Normal Velocity Processing
        v = float(msg.linear.x)      # Forward/Backward speed (m/s)
        omega = float(msg.angular.z) # Turning speed (rad/s)
        
        r = float(self.get_parameter('wheel_radius').value)
        w = float(self.get_parameter('track_width').value)
        skid_factor = float(self.get_parameter('skid_factor').value)
        w_eff = w * skid_factor
        steps_per_rev = float(self.get_parameter('steps_per_rev').value)

        # Differential drive inverse kinematics for skid-steer using effective track width
        v_left = v - (omega * w_eff / 2.0)
        v_right = v + (omega * w_eff / 2.0)

        # Convert wheel linear speed (m/s) to step frequency (steps/sec)
        circumference = 2.0 * math.pi * r
        conversion_factor = steps_per_rev / circumference 
        
        # Determine direction mapping for discrete 4-direction Teensy firmware ("F", "B", "L", "R"):
        # Case 1: Pure stop
        if abs(v) < 0.02 and abs(omega) < 0.05:
            direction = "F"
            step_speed = 0
        # Case 2: In-place or dominant rotation (rotate-to-heading)
        elif abs(omega) >= 0.15 and (abs(v) < 0.10 or abs(omega * w_eff / 2.0) > 0.5 * abs(v)):
            direction = "L" if omega > 0 else "R"
            step_speed = int(round(abs(omega * w_eff / 2.0) * conversion_factor))
        # Case 3: Linear translation (forward or backward)
        elif abs(v) >= 0.02:
            direction = "F" if v > 0 else "B"
            step_speed = int(round(abs(v) * conversion_factor))
        # Case 4: Gentle residual turning
        elif abs(omega) >= 0.05:
            direction = "L" if omega > 0 else "R"
            step_speed = int(round(abs(omega * w_eff / 2.0) * conversion_factor))
        else:
            direction = "F"
            step_speed = 0

        self.current_cmd_dir = direction

        # Immediately publish /actual_vel in real-time for zero-latency RViz odometry!
        if step_speed == 0:
            actual_linear = 0.0
            actual_angular = 0.0
        elif direction == "F":
            actual_linear = float(step_speed / conversion_factor)
            actual_angular = 0.0
        elif direction == "B":
            actual_linear = -float(step_speed / conversion_factor)
            actual_angular = 0.0
        elif direction == "L":
            actual_linear = 0.0
            actual_angular = float((2.0 * step_speed / conversion_factor) / w_eff)
        elif direction == "R":
            actual_linear = 0.0
            actual_angular = -float((2.0 * step_speed / conversion_factor) / w_eff)
        else:
            actual_linear = 0.0
            actual_angular = 0.0

        actual_vel_msg = Twist()
        actual_vel_msg.linear.x = actual_linear
        actual_vel_msg.angular.z = actual_angular
        self.actual_vel_pub.publish(actual_vel_msg)

        current_time = time.time()
        time_since_last = current_time - self.last_sent_time

        # Check conditions to send serial command to Teensy:
        # 1. Stop command (speed 0) -> ALWAYS send immediately to stop motors without delay
        # 2. Direction change (e.g. F -> B or F -> L) -> Protect against reverse-torque shock
        # 3. Speed update -> only send if change is meaningful (>= 15 steps/sec) and at least 150ms apart
        # 4. Periodic keep-alive -> send every 1.0s (1 Hz) while moving

        dir_changed = (direction != self.last_sent_dir)
        speed_diff = abs(step_speed - self.last_sent_step_speed)

        should_send = False
        is_stopping = (step_speed == 0 and self.last_sent_step_speed > 0)

        if is_stopping:
            should_send = True
        elif dir_changed:
            should_send = True
        elif speed_diff >= 15 and time_since_last >= 0.15:
            should_send = True
        elif time_since_last >= 1.0:
            should_send = True

        if should_send and self.serial_conn and self.serial_conn.is_open:
            # If direction reversed while wheels were spinning, insert a momentary zero pause
            # to let motor inertia settle and avoid mechanical gear/belt shock
            if dir_changed and self.last_sent_step_speed > 50:
                stop_packet = json.dumps({"step/sec": 0, "dir": self.last_sent_dir}) + "\n"
                try:
                    with self.serial_lock:
                        self.serial_conn.write(stop_packet.encode('utf-8'))
                    time.sleep(0.04)
                except Exception:
                    pass

            command_dict = {
                "step/sec": step_speed,
                "dir": direction
            }
            cmd_packet = json.dumps(command_dict) + "\n"

            try:
                with self.serial_lock:
                    self.serial_conn.write(cmd_packet.encode('utf-8'))
                self.last_sent_dir = direction
                self.last_sent_step_speed = step_speed
                self.last_sent_time = current_time
            except (serial.SerialException, OSError) as e:
                self.handle_serial_disconnect(f"write error: {e}")
            except Exception as e:
                self.get_logger().error(f"Serial write failed: {e}")

    def read_serial_feedback_loop(self):
        """Continuously reads incoming lines from Teensy and automatically reconnects if dropped."""
        while self.running and rclpy.ok():
            if not self.serial_conn or not self.serial_conn.is_open:
                time.sleep(1.5)
                self.connect_serial()
                continue

            try:
                line = ""
                with self.serial_lock:
                    if self.serial_conn and self.serial_conn.in_waiting > 0:
                        line = self.serial_conn.readline().decode('utf-8', errors='ignore').strip()
                
                if line:
                    self.process_feedback_line(line)
                else:
                    time.sleep(0.01)
            except (serial.SerialException, OSError) as e:
                self.handle_serial_disconnect(f"read error: {e}")
                time.sleep(1.0)
            except Exception as e:
                self.get_logger().warn(f"Serial read unexpected error: {e}")
                time.sleep(0.05)

    def process_feedback_line(self, line: str):
        # Expecting JSON like: {"LM":0,"RM":0,"EM":0,"ALM1":0,"ALM2":0,"ALM3":0,"ALM4":0}
        if not (line.startswith('{') and line.endswith('}')):
            return

        try:
            data = json.loads(line)
            if 'LM' not in data and 'lm' not in data:
                return

            lm_rps = float(data.get('LM', data.get('lm', 0.0)))
            rm_rps = float(data.get('RM', data.get('rm', 0.0)))

            # Parse EM and ALM1..4 (safely handling int, float, or str)
            em_val = int(float(data.get('EM', data.get('em', 0))))
            alm1_val = int(float(data.get('ALM1', data.get('alm1', 0))))
            alm2_val = int(float(data.get('ALM2', data.get('alm2', 0))))
            alm3_val = int(float(data.get('ALM3', data.get('alm3', 0))))
            alm4_val = int(float(data.get('ALM4', data.get('alm4', 0))))

            em_active = (em_val == 1)
            active_alarms = []
            if alm1_val == 1:
                active_alarms.append('ALM1')
            if alm2_val == 1:
                active_alarms.append('ALM2')
            if alm3_val == 1:
                active_alarms.append('ALM3')
            if alm4_val == 1:
                active_alarms.append('ALM4')

            driver_alarms_active = len(active_alarms) > 0
            new_fault_active = em_active or driver_alarms_active

            # Check state transition for logging and immediate safety action
            with self.state_lock:
                state_changed = (new_fault_active != self.has_active_fault)
                self.emergency_stop_active = em_active
                self.driver_alarms = {
                    'ALM1': alm1_val,
                    'ALM2': alm2_val,
                    'ALM3': alm3_val,
                    'ALM4': alm4_val
                }
                self.has_active_fault = new_fault_active

            # Handle state transitions
            if state_changed:
                if new_fault_active:
                    reasons = []
                    if em_active:
                        reasons.append("EMERGENCY BUTTON PRESSED (Driver Power OFF)")
                    if active_alarms:
                        reasons.append(f"Driver Alarms: {', '.join(active_alarms)}")
                    self.get_logger().error(
                        f"🚨 HARDWARE FAULT DETECTED FROM TEENSY: {'; '.join(reasons)}! Motors disabled."
                    )
                    # Send immediate stop command and zero out actual velocity
                    self.send_stop_command()
                    zero_msg = Twist()
                    self.actual_vel_pub.publish(zero_msg)
                else:
                    self.get_logger().info(
                        "✅ HARDWARE FAULT CLEARED: Emergency button released and all driver alarms (ALM1-ALM4) normal (0). Motor drive restored."
                    )
            elif new_fault_active and self.last_sent_step_speed > 0:
                # Persistent safeguard: immediately stop if fault persists but command was non-zero
                self.send_stop_command()
                zero_msg = Twist()
                self.actual_vel_pub.publish(zero_msg)

            # 1. Publish Emergency status Bool
            em_msg = Bool()
            em_msg.data = em_active
            self.emergency_pub.publish(em_msg)

            # 2. Publish Driver Alarm status Bool
            alm_msg = Bool()
            alm_msg.data = driver_alarms_active
            self.driver_alarm_pub.publish(alm_msg)

            # 3. Publish Comprehensive Hardware Status JSON String
            status_payload = {
                "LM": lm_rps,
                "RM": rm_rps,
                "EM": em_val,
                "ALM1": alm1_val,
                "ALM2": alm2_val,
                "ALM3": alm3_val,
                "ALM4": alm4_val,
                "emergency_stop": em_active,
                "driver_alarm": driver_alarms_active,
                "active_alarms": active_alarms,
                "driving_enabled": not new_fault_active
            }
            status_str = String()
            status_str.data = json.dumps(status_payload)
            self.hardware_status_pub.publish(status_str)

            # 4. Publish Standard ROS 2 Diagnostics
            self.publish_diagnostics(em_active, alm1_val, alm2_val, alm3_val, alm4_val, lm_rps, rm_rps)

            # 5. Raw feedback Twist for telemetry & velocity monitoring
            if new_fault_active:
                actual_linear_x = 0.0
                actual_angular_z = 0.0
            else:
                # If Teensy sends unsigned magnitudes, apply direction from current motion command
                # When LM or RM are already signed (negative values present), respect them.
                if lm_rps >= 0.0 and rm_rps >= 0.0:
                    if self.current_cmd_dir == "B":
                        lm_rps = -lm_rps
                        rm_rps = -rm_rps
                    elif self.current_cmd_dir == "L":
                        # Left in-place turn: Left wheel backward (-), Right wheel forward (+)
                        lm_rps = -lm_rps
                        rm_rps = rm_rps
                    elif self.current_cmd_dir == "R":
                        # Right in-place turn: Left wheel forward (+), Right wheel backward (-)
                        lm_rps = lm_rps
                        rm_rps = -rm_rps

                r = float(self.get_parameter('wheel_radius').value)
                w = float(self.get_parameter('track_width').value)

                # Convert RPS (rotations/sec) to linear speed of each wheel (m/s)
                # v = 2 * pi * r * RPS
                v_left = 2.0 * math.pi * r * lm_rps
                v_right = 2.0 * math.pi * r * rm_rps

                # Differential / skid-steer forward kinematics
                actual_linear_x = (v_right + v_left) / 2.0
                actual_angular_z = (v_right - v_left) / w

            feedback_msg = Twist()
            feedback_msg.linear.x = actual_linear_x
            feedback_msg.angular.z = actual_angular_z
            self.raw_feedback_pub.publish(feedback_msg)

        except (json.JSONDecodeError, ValueError):
            # Skip invalid/corrupted packets
            pass

    def publish_diagnostics(self, em_active, alm1, alm2, alm3, alm4, lm_rps, rm_rps):
        """Publishes standard ROS 2 DiagnosticArray messages for dashboard & monitoring tools."""
        diag_arr = DiagnosticArray()
        diag_arr.header.stamp = self.get_clock().now().to_msg()

        # Emergency stop status
        em_status = DiagnosticStatus()
        em_status.name = "Teensy Motor Controller: Emergency Stop"
        em_status.hardware_id = "Teensy_EStop"
        if em_active:
            em_status.level = DiagnosticStatus.ERROR
            em_status.message = "Emergency Button Pressed! Driver Power OFF"
        else:
            em_status.level = DiagnosticStatus.OK
            em_status.message = "Driver Power ON"
        em_status.values = [
            KeyValue(key="EM", value=str(1 if em_active else 0))
        ]
        diag_arr.status.append(em_status)

        # Motor drivers alarms status (ALM1 - ALM4)
        for idx, alm in enumerate([alm1, alm2, alm3, alm4], start=1):
            drv_status = DiagnosticStatus()
            drv_status.name = f"Teensy Motor Controller: Driver {idx} Alarm"
            drv_status.hardware_id = f"Motor_Driver_{idx}"
            if alm == 1:
                drv_status.level = DiagnosticStatus.ERROR
                drv_status.message = f"ALARM TRIGGERED on Driver {idx}"
            else:
                drv_status.level = DiagnosticStatus.OK
                drv_status.message = "No Alarm"
            drv_status.values = [
                KeyValue(key=f"ALM{idx}", value=str(alm))
            ]
            diag_arr.status.append(drv_status)

        # Overall motor drive status
        overall_status = DiagnosticStatus()
        overall_status.name = "Teensy Motor Controller: Drive Interlock"
        overall_status.hardware_id = "Teensy_Drive_Interlock"
        if em_active or (alm1 or alm2 or alm3 or alm4):
            overall_status.level = DiagnosticStatus.ERROR
            overall_status.message = "MOTORS INHIBITED (Hardware Fault Active)"
        else:
            overall_status.level = DiagnosticStatus.OK
            overall_status.message = "Drive Enabled"
        overall_status.values = [
            KeyValue(key="LM_RPS", value=f"{lm_rps:.4f}"),
            KeyValue(key="RM_RPS", value=f"{rm_rps:.4f}")
        ]
        diag_arr.status.append(overall_status)

        self.diagnostics_pub.publish(diag_arr)

    def destroy_node(self):
        self.running = False
        try:
            self.send_stop_command()
        except Exception:
            pass
        if hasattr(self, 'read_thread') and self.read_thread.is_alive():
            self.read_thread.join(timeout=0.5)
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
        try:
            bridge.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass


if __name__ == '__main__':
    main()
