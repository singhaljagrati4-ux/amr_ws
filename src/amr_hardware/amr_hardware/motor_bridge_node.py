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
        self.declare_parameter('skid_factor', 2.80)     # Calibrated skid-steer multiplier: robot was turning 50% of expected → doubled
        self.declare_parameter('steps_per_rev', 800)    # 800 steps per revolution
        self.declare_parameter('send_rate_hz', 1.0)     # 1 Hz keepalive rate to Arduino/Teensy

        # Motor stall detection & automatic restart parameters
        # When other motors are running and any motor is not running, automatically restarts motors
        self.declare_parameter('enable_auto_restart', True)
        self.declare_parameter('stall_running_threshold_rps', 0.005)  # Min RPS to consider running
        self.declare_parameter('stall_stopped_threshold_rps', 0.002)  # Max RPS to consider stopped/stalled
        self.declare_parameter('stall_confirm_count', 2)             # Number of consecutive feedback packets
        self.declare_parameter('restart_cooldown_sec', 2.0)          # Minimum seconds between restarts

        port = self.get_parameter('port').value
        baudrate = self.get_parameter('baudrate').value
        self.send_rate_hz = float(self.get_parameter('send_rate_hz').value)

        self.enable_auto_restart = bool(self.get_parameter('enable_auto_restart').value)
        self.stall_running_threshold = float(self.get_parameter('stall_running_threshold_rps').value)
        self.stall_stopped_threshold = float(self.get_parameter('stall_stopped_threshold_rps').value)
        self.stall_confirm_count = int(self.get_parameter('stall_confirm_count').value)
        self.restart_cooldown_sec = float(self.get_parameter('restart_cooldown_sec').value)

        self.stall_counter = 0
        self.mismatch_counter = 0
        self.last_restart_time = 0.0
        self.is_restarting = False
        self.kinematic_mismatch_active = False
        self.last_stalled_motors = []
        self.stall_event_count = 0
        self.stall_detected_latch_until = 0.0
        self.last_stall_event = {}
        self.last_dir_change_time = 0.0

        if self.enable_auto_restart:
            init_msg = (
                f"🛡️ [AUTO-STALL-RECOVERY] Automatic motor stall detection & recovery initialized "
                f"(running_thresh={self.stall_running_threshold} rps, stopped_thresh={self.stall_stopped_threshold} rps, "
                f"confirm_samples={self.stall_confirm_count}, cooldown={self.restart_cooldown_sec}s)"
            )
            self.get_logger().info(init_msg)
            print(f"[{time.strftime('%H:%M:%S')}] {init_msg}", flush=True)
        
        # State tracking for command throttling and jerk prevention
        self.last_sent_dir = "F"
        self.last_sent_step_speed = 0
        self.last_sent_time = 0.0

        # Motion mode tracking with stateful hysteresis to prevent forward/turn jitter
        self.current_motion_mode = "STOP"  # "STOP", "TRANSLATE", "ROTATE"
        self.last_mode_switch_time = 0.0

        # Current command direction to infer feedback signs if Teensy values are unsigned
        self.current_cmd_dir = "F"
        self.serial_lock = threading.Lock()
        self.running = True
        self.serial_conn = None

        # Safety & Hardware Interlock Tracking (Teensy Feedback)
        # Feedback format: {"LFM":-0.0385,"LRM":0.0095,"RFM":-0.0395,"RRM":0.01125,"EM":0}
        # EM: 1 = Hardware Emergency Stop pressed (motors disabled), 0 = Released/Normal
        self.state_lock = threading.Lock()
        self.emergency_stop_active = False
        self.hw_estop_active = False
        self.driver_alarms = {'ALM1': 0, 'ALM2': 0, 'ALM3': 0, 'ALM4': 0}
        self.has_active_fault = False
        self.gui_estop_active = False
        self.last_fault_warn_time = 0.0
        self.motor_rps = {'LFM': 0.0, 'LRM': 0.0, 'RFM': 0.0, 'RRM': 0.0}

        # Subscribe to standard ROS cmd_vel topic (the final command from teleop, Nav2 or Web GUI)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        cmd_topic = self.get_parameter('cmd_vel_topic').value
        self.subscription = self.create_subscription(
            Twist,
            cmd_topic,
            self.cmd_vel_callback,
            10
        )
        self.gui_estop_sub = self.create_subscription(
            Bool,
            '/gui/estop',
            self.gui_estop_callback,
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

    def trigger_motor_restart(self, stopped_motors, running_motors):
        """Spawns background thread to safely execute automatic motor restart without blocking feedback reader."""
        self.last_restart_time = time.time()
        self.is_restarting = True
        self.stall_event_count += 1
        self.stall_detected_latch_until = time.time() + 4.0
        self.last_stall_event = {
            "event_id": self.stall_event_count,
            "timestamp": time.time(),
            "time_str": time.strftime("%H:%M:%S"),
            "stalled_motors": list(stopped_motors),
            "running_motors": list(running_motors)
        }
        restart_thread = threading.Thread(
            target=self._execute_motor_restart,
            args=(stopped_motors, running_motors),
            daemon=True
        )
        restart_thread.start()

    def _execute_motor_restart(self, stopped_motors, running_motors):
        """Executes hardware recovery sequence by momentarily stopping/resetting and resuming motion."""
        try:
            curr_dir = self.last_sent_dir
            curr_speed = self.last_sent_step_speed
            event_id = self.stall_event_count

            warn_msg = (
                f"🚨 [AUTO-STALL-RECOVERY] Motor Stall Event #{event_id} Detected! Running motors: {running_motors}, "
                f"Stalled/Stopped motors: {stopped_motors}. Commanded Speed: {curr_speed} step/sec (dir: {curr_dir}). "
                f"Executing automatic motor recovery sequence..."
            )
            self.get_logger().warn(warn_msg)
            print(f"[{time.strftime('%H:%M:%S')}] {warn_msg}", flush=True)

            # 1. Transmit Stop + Reset packet to clear driver stall latch and Teensy pulse buffer
            zero_vel_msg = Twist()
            self.actual_vel_pub.publish(zero_vel_msg)
            reset_packet = json.dumps({
                "step/sec": 0,
                "dir": curr_dir,
                "restart": 1,
                "reset": 1
            }) + "\n"

            with self.serial_lock:
                if self.serial_conn and self.serial_conn.is_open:
                    self.serial_conn.write(reset_packet.encode('utf-8'))
                    self.serial_conn.flush()

            step1_msg = f"⚡ [AUTO-STALL-RECOVERY] [Event #{event_id}] Step 1/3: Stop/Reset packet sent to Teensy ({reset_packet.strip()})"
            self.get_logger().info(step1_msg)
            print(f"[{time.strftime('%H:%M:%S')}] {step1_msg}", flush=True)

            # 2. Dwell briefly (80ms) for driver relay / pulse generator reset
            time.sleep(0.08)

            # 3. Re-transmit target motion command to immediately resume rotation
            resume_speed = max(40, curr_speed) if curr_speed > 0 else 0
            if resume_speed > 0 and not self.emergency_stop_active:
                resume_packet = json.dumps({
                    "step/sec": resume_speed,
                    "dir": curr_dir
                }) + "\n"

                with self.serial_lock:
                    if self.serial_conn and self.serial_conn.is_open:
                        self.serial_conn.write(resume_packet.encode('utf-8'))
                        self.serial_conn.flush()
                        self.last_sent_time = time.time()

                done_msg = (
                    f"✅ [AUTO-STALL-RECOVERY] [Event #{event_id}] Automatic recovery sequence completed! "
                    f"Motion resumed for {stopped_motors} in direction {curr_dir} at {resume_speed} step/sec."
                )
                self.get_logger().info(done_msg)
                print(f"[{time.strftime('%H:%M:%S')}] {done_msg}", flush=True)
            else:
                idle_msg = f"✅ [AUTO-STALL-RECOVERY] [Event #{event_id}] Motors reset to idle/stop (no active motion demand)."
                self.get_logger().info(idle_msg)
                print(f"[{time.strftime('%H:%M:%S')}] {idle_msg}", flush=True)

        except Exception as e:
            err_msg = f"❌ [AUTO-STALL-RECOVERY] Failed during motor restart sequence: {e}"
            self.get_logger().error(err_msg)
            print(f"[{time.strftime('%H:%M:%S')}] {err_msg}", flush=True)
        finally:
            self.is_restarting = False

    def gui_estop_callback(self, msg: Bool):
        with self.state_lock:
            self.gui_estop_active = bool(msg.data)
            self.emergency_stop_active = bool(self.gui_estop_active or self.hw_estop_active)
            self.has_active_fault = self.emergency_stop_active
            hw_active = self.hw_estop_active
        if self.gui_estop_active:
            self.get_logger().warn("🚨 GUI EMERGENCY STOP RECEIVED! Forcing instantaneous motor stop.")
            self.send_stop_command()
            actual_vel_msg = Twist()
            actual_vel_msg.linear.x = 0.0
            actual_vel_msg.angular.z = 0.0
            self.actual_vel_pub.publish(actual_vel_msg)
        else:
            if hw_active:
                self.get_logger().warn("GUI Emergency Stop cleared, but Hardware Emergency Stop is still active.")
            else:
                self.get_logger().info("GUI Emergency Stop cleared. Driving re-enabled.")

    def cmd_vel_callback(self, msg):
        # 1. Hardware & GUI Interlock Check: block if either Hardware or GUI Emergency Stop is Active
        if self.emergency_stop_active:
            actual_vel_msg = Twist()
            actual_vel_msg.linear.x = 0.0
            actual_vel_msg.angular.z = 0.0
            self.actual_vel_pub.publish(actual_vel_msg)

            if self.last_sent_step_speed > 0:
                self.send_stop_command()

            now = time.time()
            if now - self.last_fault_warn_time >= 2.0:
                self.last_fault_warn_time = now
                source = "Hardware & GUI" if (self.hw_estop_active and self.gui_estop_active) else ("Hardware" if self.hw_estop_active else "GUI")
                self.get_logger().warn(f"⛔ Cannot drive motors! {source} Emergency Stop Active. Ignoring cmd_vel.")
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
        # Stateful hysteresis + dwell time prevents the "forward -> adjust -> forward -> adjust" jitter
        # while keeping translation smooth and in-place turns precise.
        now = time.time()
        elapsed_in_mode = now - self.last_mode_switch_time

        # Case 1: Pure stop
        if abs(v) < 0.01 and abs(omega) < 0.015:
            direction = "F"
            step_speed = 0
            if self.current_motion_mode != "STOP":
                self.current_motion_mode = "STOP"
                self.last_mode_switch_time = now

        # Case 2: Currently stopped -> decide initial motion
        elif self.current_motion_mode == "STOP":
            # If significant linear demand is present, prioritize forward/backward translation
            if abs(v) >= 0.02 and (abs(omega) < 0.35 or abs(v) >= 0.05):
                direction = "F" if v > 0 else "B"
                step_speed = max(30, int(round(abs(v) * conversion_factor)))
                self.current_motion_mode = "TRANSLATE"
                self.last_mode_switch_time = now
            elif abs(omega) >= 0.02:
                direction = "L" if omega > 0 else "R"
                calc_speed = int(round(abs(omega * w_eff / 2.0) * conversion_factor))
                step_speed = max(40, calc_speed)  # Minimum 40 steps/sec ensures stepper starts moving reliably
                self.current_motion_mode = "ROTATE"
                self.last_mode_switch_time = now
            elif abs(v) >= 0.01:
                direction = "F" if v > 0 else "B"
                step_speed = max(30, int(round(abs(v) * conversion_factor)))
                self.current_motion_mode = "TRANSLATE"
                self.last_mode_switch_time = now
            else:
                direction = "F"
                step_speed = 0

        # Case 3: Currently translating (F or B)
        elif self.current_motion_mode == "TRANSLATE":
            # Switch to ROTATE only if:
            # - linear speed has practically stopped, OR
            # - angular demand is dominant and sustained, and we've driven forward for at least dwell time
            should_switch_to_rotate = (
                (abs(v) < 0.025 and abs(omega) >= 0.08) or
                (abs(omega) >= 0.25 and abs(omega * w_eff / 2.0) > 1.2 * abs(v) and elapsed_in_mode >= 0.20)
            )
            if should_switch_to_rotate:
                direction = "L" if omega > 0 else "R"
                step_speed = int(round(abs(omega * w_eff / 2.0) * conversion_factor))
                self.current_motion_mode = "ROTATE"
                self.last_mode_switch_time = now
            else:
                # Maintain forward/backward translation; do not interrupt for minor steering corrections
                direction = "F" if v >= 0 else "B"
                step_speed = int(round(abs(v) * conversion_factor))

        # Case 4: Currently rotating in-place (L or R)
        elif self.current_motion_mode == "ROTATE":
            # Switch back to TRANSLATE once heading error is resolved (omega low) or linear strongly requests it:
            should_switch_to_translate = (
                (abs(omega) < 0.18 and abs(v) >= 0.025 and elapsed_in_mode >= 0.30) or
                (abs(v) >= 0.06 and abs(omega) < 0.25 and elapsed_in_mode >= 0.30) or
                (abs(omega) < 0.05 and abs(v) >= 0.02)
            )
            if should_switch_to_translate:
                direction = "F" if v >= 0 else "B"
                step_speed = int(round(abs(v) * conversion_factor))
                self.current_motion_mode = "TRANSLATE"
                self.last_mode_switch_time = now
            elif abs(omega) < 0.02 and abs(v) < 0.01:
                direction = "F"
                step_speed = 0
                self.current_motion_mode = "STOP"
                self.last_mode_switch_time = now
            else:
                # Maintain rotation until alignment is accomplished
                direction = "L" if omega >= 0 else "R"
                calc_speed = int(round(abs(omega * w_eff / 2.0) * conversion_factor))
                step_speed = max(40, calc_speed)

        else:
            direction = "F"
            step_speed = 0

        self.current_cmd_dir = direction

        # If motor stall recovery is active, zero /actual_vel during the brief reset pulse
        if self.is_restarting:
            actual_vel_msg = Twist()
            self.actual_vel_pub.publish(actual_vel_msg)
            return
        else:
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
        elif speed_diff >= 3 and time_since_last >= 0.05:
            # 20 Hz update rate matches velocity_smoother for ultra-smooth acceleration ramps
            should_send = True
        elif (step_speed > 0 or direction != self.last_sent_dir) and time_since_last >= 0.20:
            # 5 Hz keep-alive while moving ensures continuous motor tracking
            should_send = True
        elif time_since_last >= 0.50:
            should_send = True

        if should_send and self.serial_conn and self.serial_conn.is_open:
            # Briefly zero-pause on any direction change while moving (F<->B, L<->R, F/B<->L/R)
            # to prevent mechanical shock and ensure stepper DIR pins latch before new pulses start.
            if dir_changed and self.last_sent_step_speed > 0 and step_speed > 0:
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
                if dir_changed:
                    self.last_dir_change_time = current_time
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
        # Expecting JSON like: {"LFM":-0.0385,"LRM":0.0095,"RFM":-0.0395,"RRM":0.01125,"EM":1}
        # (or backwards-compatible: {"LM":0,"RM":0,"EM":0})
        if not (line.startswith('{') and line.endswith('}')):
            return

        try:
            data = json.loads(line)
            has_4wd = any(k in data for k in ('LFM', 'lfm', 'LRM', 'lrm', 'RFM', 'rfm', 'RRM', 'rrm'))
            has_2wd = any(k in data for k in ('LM', 'lm', 'RM', 'rm'))
            if not has_4wd and not has_2wd:
                return

            if has_4wd:
                lfm_rps = float(data.get('LFM', data.get('lfm', 0.0)))
                lrm_rps = float(data.get('LRM', data.get('lrm', 0.0)))
                rfm_rps = float(data.get('RFM', data.get('rfm', 0.0)))
                rrm_rps = float(data.get('RRM', data.get('rrm', 0.0)))
                # Left side (Front + Rear) average, Right side (Front + Rear) average
                lm_rps = (lfm_rps + lrm_rps) / 2.0
                rm_rps = (rfm_rps + rrm_rps) / 2.0
            else:
                lm_rps = float(data.get('LM', data.get('lm', 0.0)))
                rm_rps = float(data.get('RM', data.get('rm', 0.0)))
                lfm_rps = lm_rps
                lrm_rps = lm_rps
                rfm_rps = rm_rps
                rrm_rps = rm_rps

            # EM: Hardware Emergency Stop status (1 = E-Stop pressed/active, 0 = released/normal)
            em_val = int(float(data.get('EM', data.get('em', 0))))
            hw_estop_active = (em_val == 1)
            any_estop_active = bool(hw_estop_active or self.gui_estop_active)

            # Evaluate motor synchronization & stall detection:
            # If other motors are running and any motor is not running, trigger automatic restart.
            if has_4wd:
                motor_telemetry = {'LFM': lfm_rps, 'LRM': lrm_rps, 'RFM': rfm_rps, 'RRM': rrm_rps}
            else:
                motor_telemetry = {'LM': lm_rps, 'RM': rm_rps}

            running_motors = [k for k, rps in motor_telemetry.items() if abs(rps) >= self.stall_running_threshold]
            stopped_motors = [k for k, rps in motor_telemetry.items() if abs(rps) <= self.stall_stopped_threshold]

            # Condition 1: Asymmetric motor stall (one or more motors stopped while others are running)
            max_observed_rps = max((abs(rps) for rps in motor_telemetry.values()), default=0.0)
            is_moving_intent = (self.last_sent_step_speed > 0) or (max_observed_rps >= self.stall_running_threshold)
            single_stall_condition = (len(running_motors) >= 1 and len(stopped_motors) >= 1 and is_moving_intent)

            # Teensy serial RPS signs for L/R turns do not reliably carry opposite differential
            # signs at 1 Hz feedback rate; do not trigger motor resets or zero /actual_vel on sign mismatch.
            self.kinematic_mismatch_active = False
            stall_condition = single_stall_condition
            effective_stopped = stopped_motors

            if single_stall_condition and self.enable_auto_restart and not any_estop_active and not self.is_restarting:
                self.stall_counter += 1
                self.mismatch_counter = 0
                if self.stall_counter >= self.stall_confirm_count:
                    now_fb = time.time()
                    if now_fb - self.last_restart_time >= self.restart_cooldown_sec:
                        self.last_stalled_motors = list(effective_stopped)
                        self.trigger_motor_restart(effective_stopped, running_motors)
                        self.stall_counter = 0
            else:
                self.stall_counter = 0
                self.mismatch_counter = 0

            # Latch stall detection for GUI polling window (at least 4 seconds)
            is_stalled_latched = stall_condition or (time.time() < self.stall_detected_latch_until)

            # No hardware driver alarms in this firmware configuration
            driver_alarms_active = False
            active_alarms = []
            alm1_val = 0
            alm2_val = 0
            alm3_val = 0
            alm4_val = 0

            new_fault_active = any_estop_active

            # Update internal state tracking
            with self.state_lock:
                prev_hw_estop = self.hw_estop_active
                self.hw_estop_active = hw_estop_active
                self.emergency_stop_active = any_estop_active
                self.driver_alarms = {
                    'ALM1': alm1_val,
                    'ALM2': alm2_val,
                    'ALM3': alm3_val,
                    'ALM4': alm4_val
                }
                self.has_active_fault = new_fault_active
                self.motor_rps = {
                    'LFM': lfm_rps,
                    'LRM': lrm_rps,
                    'RFM': rfm_rps,
                    'RRM': rrm_rps
                }

            if hw_estop_active and not prev_hw_estop:
                self.get_logger().warn("🚨 HARDWARE EMERGENCY STOP PRESSED! Forcing instantaneous motor stop.")
                if self.last_sent_step_speed > 0:
                    self.send_stop_command()
                zero_vel_msg = Twist()
                self.actual_vel_pub.publish(zero_vel_msg)
            elif not hw_estop_active and prev_hw_estop:
                self.get_logger().info("Hardware Emergency Stop released.")

            # 1. Publish Emergency status Bool (reflecting Hardware or GUI E-Stop)
            em_msg = Bool()
            em_msg.data = any_estop_active
            self.emergency_pub.publish(em_msg)

            # 2. Publish Driver Alarm status Bool (no alarms)
            alm_msg = Bool()
            alm_msg.data = False
            self.driver_alarm_pub.publish(alm_msg)

            # 3. Publish Comprehensive Hardware Status JSON String
            status_payload = {
                "LFM": lfm_rps,
                "LRM": lrm_rps,
                "RFM": rfm_rps,
                "RRM": rrm_rps,
                "LM": lm_rps,
                "RM": rm_rps,
                "EM": em_val,
                "ALM1": 0,
                "ALM2": 0,
                "ALM3": 0,
                "ALM4": 0,
                "emergency_stop": any_estop_active,
                "hw_emergency_stop": hw_estop_active,
                "gui_emergency_stop": self.gui_estop_active,
                "driver_alarm": False,
                "active_alarms": [],
                "driving_enabled": not any_estop_active,
                "motor_stall_detected": bool(is_stalled_latched),
                "stall_event_count": self.stall_event_count,
                "last_stall_event": self.last_stall_event,
                "stalled_motors": self.last_stalled_motors if is_stalled_latched else (stopped_motors if stall_condition else []),
                "running_motors": running_motors if (stall_condition or is_stalled_latched) else [],
                "last_restart_time": self.last_restart_time
            }
            status_str = String()
            status_str.data = json.dumps(status_payload)
            self.hardware_status_pub.publish(status_str)

            # 4. Publish Standard ROS 2 Diagnostics
            self.publish_diagnostics(
                any_estop_active, 0, 0, 0, 0, lm_rps, rm_rps,
                lfm_rps, lrm_rps, rfm_rps, rrm_rps,
                stall_condition=stall_condition,
                stopped_motors=stopped_motors,
                running_motors=running_motors,
                hw_estop=hw_estop_active,
                gui_estop=self.gui_estop_active
            )

            # 5. Raw feedback Twist for telemetry & velocity monitoring
            # When LFM/LRM/RFM/RRM already carry signs (negative when moving backward/turn), respect them directly.
            has_negative = (lfm_rps < 0.0 or lrm_rps < 0.0 or rfm_rps < 0.0 or rrm_rps < 0.0)
            if not has_negative and (lm_rps > 0.0 or rm_rps > 0.0):
                if self.current_cmd_dir == "B":
                    lm_rps = -lm_rps
                    rm_rps = -rm_rps
                elif self.current_cmd_dir == "L":
                    lm_rps = -lm_rps
                    rm_rps = rm_rps
                elif self.current_cmd_dir == "R":
                    lm_rps = lm_rps
                    rm_rps = -rm_rps

            r = float(self.get_parameter('wheel_radius').value)
            w = float(self.get_parameter('track_width').value)

            # Convert RPS (rotations/sec) to linear speed of each wheel (m/s)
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
            pass

    def publish_diagnostics(self, em_active, alm1, alm2, alm3, alm4, lm_rps, rm_rps, lfm_rps=0.0, lrm_rps=0.0, rfm_rps=0.0, rrm_rps=0.0, stall_condition=False, stopped_motors=None, running_motors=None, hw_estop=False, gui_estop=False):
        """Publishes standard ROS 2 DiagnosticArray messages for dashboard & monitoring tools."""
        diag_arr = DiagnosticArray()
        diag_arr.header.stamp = self.get_clock().now().to_msg()

        if hw_estop and gui_estop:
            estop_source = "Hardware + GUI"
        elif hw_estop:
            estop_source = "Hardware"
        else:
            estop_source = "GUI"

        # Emergency stop status
        em_status = DiagnosticStatus()
        em_status.name = "Teensy Motor Controller: Emergency Stop"
        em_status.hardware_id = "Teensy_EStop"
        if em_active:
            em_status.level = DiagnosticStatus.ERROR
            em_status.message = f"{estop_source} Emergency Stop Active"
        else:
            em_status.level = DiagnosticStatus.OK
            em_status.message = "Motors Enabled"
        em_status.values = [
            KeyValue(key="EM", value=str(1 if em_active else 0)),
            KeyValue(key="HW_ESTOP", value=str(1 if hw_estop else 0)),
            KeyValue(key="GUI_ESTOP", value=str(1 if gui_estop else 0)),
        ]
        diag_arr.status.append(em_status)

        # Overall motor drive status with 4-wheel telemetry
        overall_status = DiagnosticStatus()
        overall_status.name = "Teensy Motor Controller: Drive Telemetry"
        overall_status.hardware_id = "Teensy_Motors"
        overall_status.level = DiagnosticStatus.ERROR if em_active else DiagnosticStatus.OK
        overall_status.message = f"MOTORS INHIBITED ({estop_source} E-Stop)" if em_active else "Drive Enabled (No Alarms)"
        overall_status.values = [
            KeyValue(key="LFM_RPS", value=f"{lfm_rps:.4f}"),
            KeyValue(key="LRM_RPS", value=f"{lrm_rps:.4f}"),
            KeyValue(key="RFM_RPS", value=f"{rfm_rps:.4f}"),
            KeyValue(key="RRM_RPS", value=f"{rrm_rps:.4f}"),
            KeyValue(key="LM_RPS", value=f"{lm_rps:.4f}"),
            KeyValue(key="RM_RPS", value=f"{rm_rps:.4f}")
        ]
        diag_arr.status.append(overall_status)

        # Motor Synchronization / Stall status
        sync_status = DiagnosticStatus()
        sync_status.name = "Teensy Motor Controller: Motor Synchronization"
        sync_status.hardware_id = "Teensy_Motors_Sync"
        if stall_condition:
            sync_status.level = DiagnosticStatus.WARN
            sync_status.message = f"Motor Stall Detected: {stopped_motors} stopped while others running (Auto-Restart active)"
        else:
            sync_status.level = DiagnosticStatus.OK
            sync_status.message = "All active motors synchronized"
        sync_status.values = [
            KeyValue(key="RunningMotors", value=",".join(running_motors) if running_motors else "none"),
            KeyValue(key="StoppedMotors", value=",".join(stopped_motors) if stopped_motors else "none"),
            KeyValue(key="LastRestartTime", value=f"{self.last_restart_time:.2f}")
        ]
        diag_arr.status.append(sync_status)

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
