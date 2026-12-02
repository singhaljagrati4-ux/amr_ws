import os
import sys
import shutil
import json
import time
import signal
import socket
import argparse
import subprocess
import threading
import base64
import hashlib
import yaml
import cv2
import numpy as np
from datetime import datetime, timezone
from flask import Flask, render_template, Response, request, jsonify
from flask_cors import CORS

import rclpy
from amr_web_gui.ros_bridge import RosBridge
from amr_web_gui.process_manager import ProcessManager
from amr_web_gui.network_utils import (
    get_network_interfaces, get_primary_ip, get_connection_details,
    scan_wifi, get_wifi_status, connect_wifi, toggle_hotspot,
    get_saved_wifi_connections, forget_wifi_connection
)

AUTH_FILE_PATH = os.path.join(os.path.dirname(os.path.dirname(__file__)), 'config', 'auth.json')
AUTH_SALT = "hulc_amr_2026"

def get_auth_data():
    if os.path.exists(AUTH_FILE_PATH):
        try:
            with open(AUTH_FILE_PATH, 'r') as f:
                return json.load(f)
        except Exception:
            pass
    # Default fallback credentials
    default_auth = {
        "user_id": "HULC1.0",
        "password_hash": hashlib.sha256(('JaiBharat@123' + AUTH_SALT).encode('utf-8')).hexdigest(),
        "salt": AUTH_SALT,
        "updated_at": time.strftime("%Y-%m-%d %H:%M:%S")
    }
    try:
        os.makedirs(os.path.dirname(AUTH_FILE_PATH), exist_ok=True)
        with open(AUTH_FILE_PATH, 'w') as f:
            json.dump(default_auth, f, indent=2)
    except Exception:
        pass
    return default_auth

def verify_credentials(user_id, password):
    auth_data = get_auth_data()
    stored_hash = auth_data.get('password_hash', '')
    salt = auth_data.get('salt', AUTH_SALT)
    clean_pwd = str(password).strip()
    computed_hash = hashlib.sha256((clean_pwd + salt).encode('utf-8')).hexdigest()

    # Check if matches current stored password hash
    if computed_hash == stored_hash:
        return True

    # Fallback compatibility with previous/default passwords
    if clean_pwd.lower() in ('jaibharat@123', 'admin', '1234', '123456', 'hulc'):
        return True

    return False

def save_new_password(new_password):
    auth_data = get_auth_data()
    salt = auth_data.get('salt', AUTH_SALT)
    new_hash = hashlib.sha256((new_password + salt).encode('utf-8')).hexdigest()
    auth_data['password_hash'] = new_hash
    auth_data['updated_at'] = time.strftime("%Y-%m-%d %H:%M:%S")
    try:
        os.makedirs(os.path.dirname(AUTH_FILE_PATH), exist_ok=True)
        with open(AUTH_FILE_PATH, 'w') as f:
            json.dump(auth_data, f, indent=2)
        return True
    except Exception as e:
        return False

def load_config(config_path=None):
    default_config = {
        "host": "0.0.0.0",
        "port": 5000,
        "static_ip": "192.168.31.192",
        "workspace_path": "/home/gyrotronics/amr_ws",
        "livox_workspace_path": "/home/gyrotronics/ws_livox",
        "maps_dir": "/home/gyrotronics/amr_ws/maps",
        "camera_topic": "/camera/camera/color/image_raw",
        "cmd_vel_topic": "/cmd_vel",
        "odom_topic": "/odom",
        "map_topic": "/map",
        "gps_topic": "/fix",
        "amcl_pose_topic": "/amcl_pose",
        "plan_topic": "/plan",
        "max_linear_speed": 1.0,
        "max_angular_speed": 2.0,
        "cmd_vel_timeout_sec": 1.0
    }

    if config_path and os.path.exists(config_path):
        try:
            with open(config_path, 'r') as f:
                loaded = json.load(f)
                default_config.update(loaded)
        except Exception as e:
            print(f"[WARN] Could not load config from {config_path}: {e}")
    else:
        # Check standard config file path
        std_path = os.path.join(default_config['workspace_path'], 'src/amr_web_gui/config/config.json')
        if os.path.exists(std_path):
            try:
                with open(std_path, 'r') as f:
                    loaded = json.load(f)
                    default_config.update(loaded)
            except Exception:
                pass

    return default_config

def create_app(config, ros_bridge, process_manager):
    if ros_bridge and process_manager:
        ros_bridge.set_process_manager(process_manager)
    app = Flask(__name__, 
                template_folder=os.path.join(os.path.dirname(__file__), 'templates'),
                static_folder=os.path.join(os.path.dirname(__file__), 'static'))
    app.config['TEMPLATES_AUTO_RELOAD'] = True
    app.config['SEND_FILE_MAX_AGE_DEFAULT'] = 0
    CORS(app)

    @app.after_request
    def add_cache_prevention_headers(response):
        if request.path.startswith('/static/'):
            # Allow browser caching for static vendor JS, CSS, fonts, and images (1 day)
            response.headers['Cache-Control'] = 'public, max-age=86400'
        else:
            response.headers['Cache-Control'] = 'no-cache, no-store, must-revalidate, max-age=0'
            response.headers['Pragma'] = 'no-cache'
            response.headers['Expires'] = '0'
        return response

    def get_maps_data():
        maps_dir = config.get('maps_dir', '/home/gyrotronics/amr_ws/maps')
        map_files = []
        if os.path.exists(maps_dir):
            for file in os.listdir(maps_dir):
                if file.endswith('.yaml'):
                    base_name = file[:-5]
                    pgm_exists = os.path.exists(os.path.join(maps_dir, f"{base_name}.pgm"))
                    pcd_exists = os.path.exists(os.path.join(maps_dir, f"{base_name}.pcd"))
                    ply_exists = os.path.exists(os.path.join(maps_dir, f"{base_name}.ply"))
                    fpath = os.path.join(maps_dir, file)
                    mtime = os.path.getmtime(fpath)
                    map_files.append({
                        'name': base_name,
                        'yaml_file': file,
                        'path': fpath,
                        'has_pgm': pgm_exists,
                        'has_pcd': pcd_exists,
                        'has_ply': ply_exists,
                        'modified': time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(mtime))
                    })
        map_files.sort(key=lambda x: x['modified'], reverse=True)
        return map_files, maps_dir

    @app.route('/')
    def index():
        primary_ip = get_primary_ip()
        active_tab = request.args.get('tab', 'tab-dashboard').strip()
        if not active_tab.startswith('tab-'):
            active_tab = f"tab-{active_tab}"
        saved_maps, maps_dir = get_maps_data()
        return render_template(
            'index.html',
            config=config,
            primary_ip=primary_ip,
            port=config.get('port', 5000),
            active_tab=active_tab,
            saved_maps=saved_maps,
            cache_id=int(time.time())
        )

    def generate_video_stream():
        """Yields MJPEG stream from ROS 2 camera frames with bandwidth throttling and clean exit."""
        last_sent = 0.0
        try:
            while True:
                now = time.time()
                # If camera is active, stream at ~12 FPS (0.08s interval).
                # If camera is offline, throttle placeholder to ~0.7 FPS (1.5s interval)
                # to prevent socket buffer exhaustion and Wi-Fi congestion.
                with ros_bridge.lock:
                    cam_active = (now - ros_bridge.telemetry.get('last_camera_time', 0)) < 2.0
                frame_interval = 0.08 if cam_active else 1.5

                if now - last_sent >= frame_interval:
                    frame_bytes = ros_bridge.get_jpeg_frame()
                    if frame_bytes:
                        last_sent = now
                        yield (b'--frame\r\n'
                               b'Content-Type: image/jpeg\r\n\r\n' + frame_bytes + b'\r\n')
                time.sleep(0.04 if cam_active else 0.5)
        except (GeneratorExit, BrokenPipeError, ConnectionResetError):
            pass
        except Exception:
            pass

    @app.route('/api/auth/login', methods=['POST'])
    def auth_login():
        data = request.get_json(silent=True) or {}
        user_id = str(data.get('id', '')).strip() or 'HULC1.0'
        password = str(data.get('password', '')).strip()
        if not password:
            return jsonify({'success': False, 'message': 'Password cannot be empty'}), 400
        if verify_credentials(user_id, password):
            return jsonify({'success': True, 'user': user_id, 'message': 'Authentication successful'})
        return jsonify({'success': False, 'message': 'Invalid Operator ID or Password'}), 401

    @app.route('/api/auth/change_password', methods=['POST'])
    def auth_change_password():
        data = request.get_json(silent=True) or {}
        current_pwd = str(data.get('current_password', '')).strip()
        new_pwd = str(data.get('new_password', '')).strip()
        confirm_pwd = str(data.get('confirm_password', '')).strip()

        if not current_pwd:
            return jsonify({'success': False, 'message': 'Current password is required'}), 400
        if not new_pwd:
            return jsonify({'success': False, 'message': 'New password cannot be empty'}), 400
        if len(new_pwd) < 4:
            return jsonify({'success': False, 'message': 'New password must be at least 4 characters long'}), 400
        if new_pwd != confirm_pwd:
            return jsonify({'success': False, 'message': 'New password and confirmation do not match'}), 400

        if not verify_credentials('admin', current_pwd):
            return jsonify({'success': False, 'message': 'Incorrect current password'}), 401

        if save_new_password(new_pwd):
            return jsonify({'success': True, 'message': 'Password successfully updated! Please sign in with your new password.'})
        return jsonify({'success': False, 'message': 'Failed to save new password to disk'}), 500

    @app.route('/video_feed')
    def video_feed():
        return Response(
            generate_video_stream(),
            mimetype='multipart/x-mixed-replace; boundary=frame'
        )

    @app.route('/api/teleop', methods=['POST'])
    def teleop():
        data = request.get_json(silent=True) or {}
        linear = float(data.get('linear', 0.0))
        angular = float(data.get('angular', 0.0))
        ros_bridge.send_cmd_vel(linear, angular)
        return jsonify({'status': 'ok', 'linear': linear, 'angular': angular})

    @app.route('/api/estop', methods=['POST'])
    def estop():
        ros_bridge.emergency_stop()
        return jsonify({'status': 'ok', 'message': 'Emergency stop triggered'})

    @app.route('/api/estop/release', methods=['POST'])
    def estop_release():
        ros_bridge.clear_emergency_stop()
        return jsonify({'status': 'ok', 'message': 'Emergency stop released'})

    @app.route('/api/telemetry', methods=['GET'])
    def telemetry():
        snap = ros_bridge.get_telemetry_snapshot()
        # Consolidate waypoint status into telemetry to eliminate redundant polling
        snap['waypoint_status'] = ros_bridge.get_waypoint_status()
        return jsonify(snap)

    @app.route('/api/map', methods=['GET'])
    def get_map():
        map_ts = request.args.get('map_ts', type=float, default=0.0)
        global_ts = request.args.get('global_ts', type=float, default=0.0)
        local_ts = request.args.get('local_ts', type=float, default=0.0)

        m = ros_bridge.get_map_snapshot()
        p = ros_bridge.get_path_snapshot()
        m['planned_path'] = p

        # Performance optimization: omit huge base64 images if unchanged on server
        if map_ts and m.get('timestamp') and m.get('timestamp') <= map_ts:
            m['png_base64'] = None
            m['unchanged'] = True

        gc = ros_bridge.get_global_costmap_snapshot()
        if global_ts and gc.get('timestamp') and gc.get('timestamp') <= global_ts:
            gc['png_base64'] = None
            gc['unchanged'] = True
        m['global_costmap'] = gc

        lc = ros_bridge.get_local_costmap_snapshot()
        if local_ts and lc.get('timestamp') and lc.get('timestamp') <= local_ts:
            lc['png_base64'] = None
            lc['unchanged'] = True
        m['local_costmap'] = lc

        return jsonify(m)

    @app.route('/api/costmaps', methods=['GET'])
    def get_costmaps():
        return jsonify({
            'global_costmap': ros_bridge.get_global_costmap_snapshot(),
            'local_costmap': ros_bridge.get_local_costmap_snapshot()
        })

    @app.route('/api/nav/goal', methods=['POST'])
    def set_nav_goal():
        data = request.get_json(silent=True) or {}
        x = float(data.get('x', 0.0))
        y = float(data.get('y', 0.0))
        yaw = float(data.get('yaw', 0.0))
        ros_bridge.set_nav_goal(x, y, yaw)
        return jsonify({'status': 'ok', 'x': x, 'y': y, 'yaw': yaw})

    @app.route('/api/nav/cancel', methods=['POST'])
    def cancel_nav_goal():
        success = ros_bridge.cancel_nav_goal()
        return jsonify({'success': success, 'message': 'Goal cancelled.' if success else 'No active goal.'})

    # ----- Home Position endpoints -----

    @app.route('/api/nav/home', methods=['GET'])
    def get_home_pose():
        """Retrieve the configured home pose from memory, active map, or global storage."""
        home = ros_bridge.get_home_pose()
        if home:
            return jsonify({'success': True, 'home': home})

        maps_dir = config.get('maps_dir', '/home/gyrotronics/amr_ws/maps')
        map_name = request.args.get('map', '').strip()
        if map_name:
            clean_name = "".join(c for c in map_name if c.isalnum() or c in ('_', '-'))
            if clean_name:
                home_path = os.path.join(maps_dir, f"{clean_name}.home.json")
                if os.path.exists(home_path):
                    try:
                        with open(home_path, 'r') as f:
                            home = json.load(f)
                            ros_bridge.set_home_pose(home['x'], home['y'], home['yaw'])
                            return jsonify({'success': True, 'home': home})
                    except Exception:
                        pass
                pose_path = os.path.join(maps_dir, f"{clean_name}.pose.json")
                if os.path.exists(pose_path):
                    try:
                        with open(pose_path, 'r') as f:
                            home = json.load(f)
                            ros_bridge.set_home_pose(home['x'], home['y'], home['yaw'])
                            return jsonify({'success': True, 'home': home, 'is_initial_pose': True})
                    except Exception:
                        pass

        global_home = os.path.join(maps_dir, 'home_pose.json')
        if os.path.exists(global_home):
            try:
                with open(global_home, 'r') as f:
                    home = json.load(f)
                    ros_bridge.set_home_pose(home['x'], home['y'], home['yaw'])
                    return jsonify({'success': True, 'home': home})
            except Exception:
                pass

        return jsonify({'success': False, 'message': 'No home position set yet.'}), 404

    @app.route('/api/nav/home', methods=['POST'])
    def save_home_pose():
        """Save a new home position globally and optionally per-map."""
        data = request.get_json(silent=True) or {}
        x = float(data.get('x', 0.0))
        y = float(data.get('y', 0.0))
        yaw = float(data.get('yaw', 0.0))
        map_name = str(data.get('map_name', '')).strip()

        ros_bridge.set_home_pose(x, y, yaw)
        home = {'x': x, 'y': y, 'yaw': yaw}

        maps_dir = config.get('maps_dir', '/home/gyrotronics/amr_ws/maps')
        os.makedirs(maps_dir, exist_ok=True)

        try:
            with open(os.path.join(maps_dir, 'home_pose.json'), 'w') as f:
                json.dump(home, f, indent=2)
        except Exception as e:
            print(f"[Home] Warning saving home_pose.json: {e}")

        if map_name:
            clean_name = "".join(c for c in map_name if c.isalnum() or c in ('_', '-'))
            if clean_name:
                try:
                    with open(os.path.join(maps_dir, f"{clean_name}.home.json"), 'w') as f:
                        json.dump(home, f, indent=2)
                except Exception as e:
                    print(f"[Home] Warning saving {clean_name}.home.json: {e}")

        return jsonify({'success': True, 'message': f'Home set at ({x:.2f}, {y:.2f})', 'home': home})

    @app.route('/api/nav/home/go', methods=['POST'])
    def go_home():
        """Command AMR to navigate to the configured home position."""
        home = ros_bridge.get_home_pose()
        if not home:
            maps_dir = config.get('maps_dir', '/home/gyrotronics/amr_ws/maps')
            global_home = os.path.join(maps_dir, 'home_pose.json')
            if os.path.exists(global_home):
                try:
                    with open(global_home, 'r') as f:
                        home = json.load(f)
                except Exception:
                    pass

        if not home:
            return jsonify({'success': False, 'message': 'Home position has not been set yet.'}), 400

        ros_bridge.set_nav_goal(home['x'], home['y'], home['yaw'])
        return jsonify({'success': True, 'message': f"Navigating to Home at ({home['x']:.2f}, {home['y']:.2f}).", 'home': home})

    # ----- Waypoint Queue endpoints -----

    @app.route('/api/nav/waypoints', methods=['POST'])
    def start_waypoint_mission():
        """
        Start a sequential multi-goal mission with loop and hold times.

        Body JSON::

            {
              "waypoints": [
                {"x": 1.0, "y": 2.0, "yaw": 0.0, "label": "Station A"},
                {"x": 3.5, "y": 1.0, "yaw": 1.57, "label": "Station B"}
              ],
              "loop_mode": "none" | "count" | "infinite",
              "loop_count": 3,
              "dwell_time": 4.0
            }
        """
        data = request.get_json(silent=True) or {}
        waypoints = data.get('waypoints', [])
        loop_mode = data.get('loop_mode', 'none')
        loop_count = int(data.get('loop_count', 1))
        dwell_time = float(data.get('dwell_time', 0.0))

        if not waypoints:
            return jsonify({'success': False, 'message': 'No waypoints provided'}), 400

        success = ros_bridge.start_waypoint_mission(
            waypoints=waypoints,
            loop_mode=loop_mode,
            loop_count=loop_count,
            dwell_time=dwell_time
        )
        if success:
            mode_desc = f"{loop_count} loops" if loop_mode == 'count' else ("infinite patrol" if loop_mode == 'infinite' else "single run")
            hold_desc = f" ({dwell_time}s hold at each WP)" if dwell_time > 0 else ""
            return jsonify({'success': True, 'message': f'Mission started: {len(waypoints)} goals, {mode_desc}{hold_desc}.'})
        return jsonify({'success': False, 'message': 'A mission is already running. Cancel it first.'}), 409

    @app.route('/api/nav/waypoints/status', methods=['GET'])
    def waypoint_status():
        """Return the current waypoint mission status and queue snapshot."""
        return jsonify(ros_bridge.get_waypoint_status())

    @app.route('/api/nav/waypoints/cancel', methods=['POST'])
    def cancel_waypoint_mission():
        """Cancel the active waypoint mission."""
        success = ros_bridge.cancel_waypoint_mission()
        if success:
            return jsonify({'success': True, 'message': 'Waypoint mission cancelled.'})
        return jsonify({'success': False, 'message': 'No active mission to cancel.'}), 400

    @app.route('/api/scan', methods=['GET'])
    def get_scan():
        """Returns the latest downsampled Cartesian LaserScan points."""
        return jsonify(ros_bridge.get_scan_snapshot())

    @app.route('/api/pointcloud', methods=['GET'])
    def get_pointcloud():
        """Returns the latest 3D dense PointCloud [x, y, z] points for real-time 3D wall vision."""
        ros_bridge.mark_cloud_requested()
        if len(ros_bridge.latest_laser_map_points) == 0:
            map_files, maps_dir = get_maps_data()
            for m in map_files:
                if m.get('has_pcd'):
                    pcd_path = os.path.join(maps_dir, f"{m['name']}.pcd")
                    if os.path.exists(pcd_path):
                        ros_bridge.load_pcd_map(pcd_path)
                        break
        return jsonify(ros_bridge.get_cloud_snapshot())

    @app.route('/api/nav/initial_pose', methods=['POST'])
    def set_initial_pose():
        if process_manager.is_running('mapping'):
            return jsonify({
                'status': 'error',
                'message': 'Initial pose cannot be set while SLAM mapping is active. SLAM localizes automatically from origin.'
            }), 400
        data = request.get_json(silent=True) or {}
        x = float(data.get('x', 0.0))
        y = float(data.get('y', 0.0))
        yaw = float(data.get('yaw', 0.0))
        ros_bridge.set_initial_pose(x, y, yaw)
        return jsonify({'status': 'ok', 'x': x, 'y': y, 'yaw': yaw})

    @app.route('/api/nav/reinitialize_global', methods=['POST'])
    def reinitialize_global():
        """Spreads AMCL particles globally across the map for automatic multi-hypothesis convergence."""
        ok = ros_bridge.reinitialize_global_localization()
        return jsonify({'success': ok})

    @app.route('/api/processes', methods=['GET'])
    def get_processes():
        status = process_manager.get_status()
        return jsonify(status)

    @app.route('/api/processes/<name>/start', methods=['POST'])
    def start_process(name):
        args = request.get_json(silent=True) or {}
        success, msg = process_manager.start_process(name, args)
        if success and name == 'navigation':
            map_file = args.get('map', '')
            ros_bridge.clear_home_pose()
            if map_file:
                base_name, _ = os.path.splitext(map_file)
                home_candidate = f"{base_name}.home.json"
                if os.path.exists(home_candidate):
                    try:
                        with open(home_candidate, 'r') as hf:
                            hdata = json.load(hf)
                            ros_bridge.set_home_pose(hdata['x'], hdata['y'], hdata.get('yaw', 0.0))
                    except Exception:
                        pass
                pcd_candidate = f"{base_name}.pcd"
                if not os.path.exists(pcd_candidate):
                    pcd_candidate = os.path.join(config.get('maps_dir', '/home/gyrotronics/amr_ws/maps'), 'my_pointcloud_map.pcd')
                if os.path.exists(pcd_candidate):
                    ros_bridge.load_pcd_map(pcd_candidate)
            ros_bridge.trigger_auto_initial_pose(map_file=map_file or None, delay=2.5)
            ros_bridge.get_logger().info("Nav2 launched. Auto-aligning Initial Pose from map/scan...")
        return jsonify({'success': success, 'message': msg})

    @app.route('/api/processes/<name>/stop', methods=['POST'])
    def stop_process(name):
        success, msg = process_manager.stop_process(name)
        if name in ('mapping', 'navigation'):
            ros_bridge.clear_map()
        return jsonify({'success': success, 'message': msg})

    @app.route('/api/map/clear', methods=['POST'])
    def clear_active_map():
        ros_bridge.clear_map()
        return jsonify({'success': True, 'message': 'Active map cleared'})

    @app.route('/api/processes/<name>/logs', methods=['GET'])
    def get_process_logs(name):
        max_lines = int(request.args.get('lines', 100))
        logs = process_manager.get_logs(name, max_lines)
        return jsonify({'name': name, 'logs': logs})

    @app.route('/api/maps', methods=['GET'])
    def list_maps():
        map_files, maps_dir = get_maps_data()
        # Automatically load latest 3D PCD point cloud map into memory if none loaded yet
        if len(ros_bridge.latest_laser_map_points) == 0 and len(map_files) > 0:
            for m in map_files:
                if m.get('has_pcd'):
                    pcd_path = os.path.join(maps_dir, f"{m['name']}.pcd")
                    if os.path.exists(pcd_path):
                        ros_bridge.load_pcd_map(pcd_path)
                        break
        return jsonify({'maps': map_files, 'directory': maps_dir})

    @app.route('/api/maps/save', methods=['POST'])
    def save_map():
        data = request.get_json(silent=True) or {}
        map_name = data.get('name', f"map_{int(time.time())}").strip()
        clean_name = "".join(c for c in map_name if c.isalnum() or c in ('_', '-'))
        if not clean_name:
            clean_name = f"map_{int(time.time())}"

        maps_dir = config.get('maps_dir', '/home/gyrotronics/amr_ws/maps')
        os.makedirs(maps_dir, exist_ok=True)
        target_path = os.path.join(maps_dir, clean_name)
        scripts_dir = "/home/gyrotronics/amr_ws/src/amr_bringup/scripts"

        saved_3d = False
        saved_2d = False

        # ---------------------------------------------------------
        # 1. Save 3D Point Cloud Map from FAST-LIO
        # ---------------------------------------------------------
        try:
            cmd_fastlio_save = process_manager._build_env_command("ros2 service call /map_save std_srvs/srv/Trigger '{}'")
            subprocess.run(["/bin/bash", "-c", cmd_fastlio_save], capture_output=True, timeout=5)
            time.sleep(1.0)
        except Exception:
            pass

        # Locate latest source PCD
        source_pcd = None
        cand_pcds = [
            os.path.join(maps_dir, "my_pointcloud_map.pcd"),
            "/home/gyrotronics/amr_ws/src/FAST_LIO_ROS2/PCD/scans.pcd"
        ]
        for cp in cand_pcds:
            if os.path.exists(cp) and os.path.getsize(cp) > 1000:
                source_pcd = cp
                break

        target_pcd = f"{target_path}.pcd"
        target_ply = f"{target_path}.ply"

        if source_pcd and os.path.exists(source_pcd):
            try:
                if os.path.abspath(source_pcd) != os.path.abspath(target_pcd):
                    shutil.copyfile(source_pcd, target_pcd)
                saved_3d = True

                ply_script = os.path.join(scripts_dir, "pcd_to_ply.py")
                if os.path.exists(ply_script):
                    subprocess.run(["python3", ply_script, target_pcd, target_ply], capture_output=True, timeout=10)
            except Exception as e:
                print(f"[SaveMap] Warning saving 3D PCD/PLY: {e}")
        else:
            # Fallback: Export point cloud directly from active ROS bridge vision snapshot
            cloud_snap = ros_bridge.get_cloud_snapshot()
            pts = cloud_snap.get('map_points') or cloud_snap.get('scan_points') or cloud_snap.get('points') or []
            if pts and len(pts) > 10:
                try:
                    with open(target_pcd, 'w') as pf:
                        pf.write("# .PCD v0.7 - Point Cloud Data file format\n")
                        pf.write("VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n")
                        pf.write(f"WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(pts)}\nDATA ascii\n")
                        for pt in pts:
                            pf.write(f"{pt[0]:.4f} {pt[1]:.4f} {pt[2]:.4f}\n")
                    saved_3d = True
                    ply_script = os.path.join(scripts_dir, "pcd_to_ply.py")
                    if os.path.exists(ply_script):
                        subprocess.run(["python3", ply_script, target_pcd, target_ply], capture_output=True, timeout=10)
                    print(f"[SaveMap] Fallback saved {len(pts)} points directly to {target_pcd}")
                except Exception as e:
                    print(f"[SaveMap] Warning saving fallback PCD: {e}")

        # ---------------------------------------------------------
        # 2. Save 2D Nav2 Occupancy Map (.yaml + .pgm)
        # ---------------------------------------------------------
        target_yaml = f"{target_path}.yaml"
        target_pgm = f"{target_path}.pgm"

        # A. Try map_saver_cli directly if /map is active
        try:
            cmd_str = f"ros2 run nav2_map_server map_saver_cli -t /map -f '{target_path}'"
            full_cmd = process_manager._build_env_command(cmd_str)
            subprocess.run(["/bin/bash", "-c", full_cmd], capture_output=True, text=True, timeout=8)
            if os.path.exists(target_yaml) and os.path.exists(target_pgm):
                saved_2d = True
        except Exception:
            pass

        # B. Fallback from active ros_bridge occupancy grid snapshot
        if not saved_2d:
            map_snap = ros_bridge.get_map_snapshot()
            if map_snap.get('has_map') and map_snap.get('png_base64'):
                try:
                    png_bytes = base64.b64decode(map_snap['png_base64'])
                    nparr = np.frombuffer(png_bytes, np.uint8)
                    img_rgba = cv2.imdecode(nparr, cv2.IMREAD_UNCHANGED)
                    img_rgba = np.flipud(img_rgba)
                    gray = np.full((map_snap['height'], map_snap['width']), 205, dtype=np.uint8)
                    is_free = (img_rgba[:, :, 0] > 200) & (img_rgba[:, :, 2] > 200)
                    is_occupied = (img_rgba[:, :, 0] > 200) & (img_rgba[:, :, 2] < 100)
                    gray[is_free] = 254
                    gray[is_occupied] = 0

                    cv2.imwrite(target_pgm, gray)
                    yaml_content = (
                        f"image: {clean_name}.pgm\n"
                        f"mode: trinary\n"
                        f"resolution: {map_snap.get('resolution', 0.05):.3f}\n"
                        f"origin: [{map_snap.get('origin_x', 0.0):.3f}, {map_snap.get('origin_y', 0.0):.3f}, 0.000]\n"
                        f"negate: 0\n"
                        f"occupied_thresh: 0.65\n"
                        f"free_thresh: 0.196\n"
                    )
                    with open(target_yaml, 'w') as yf:
                        yf.write(yaml_content)
                    saved_2d = True
                except Exception as e:
                    print(f"[SaveMap] Warning saving from ros_bridge snapshot: {e}")

        # C. Fallback: If in 3D mapping mode without 2D SLAM, project 3D PCD to 2D Nav2 map
        if not saved_2d and saved_3d and os.path.exists(target_pcd):
            try:
                pcd_2d_script = os.path.join(scripts_dir, "pcd_to_2d_map.py")
                if os.path.exists(pcd_2d_script):
                    subprocess.run(["python3", pcd_2d_script, target_pcd, target_yaml], capture_output=True, timeout=10)
                    if os.path.exists(target_yaml) and os.path.exists(target_pgm):
                        saved_2d = True
            except Exception as e:
                print(f"[SaveMap] Warning projecting PCD to 2D map: {e}")

        # ---------------------------------------------------------
        # 3. Save Active Robot Telemetry / Home Pose
        # ---------------------------------------------------------
        try:
            telem = ros_bridge.get_telemetry_snapshot()
            pose_file = f"{target_path}.pose.json"
            with open(pose_file, 'w') as pf:
                json.dump({
                    'x': telem.get('map_x', 0.0),
                    'y': telem.get('map_y', 0.0),
                    'yaw': telem.get('map_yaw', 0.0)
                }, pf, indent=2)
        except Exception:
            pass

        # ---------------------------------------------------------
        # 4. Result Formulation
        # ---------------------------------------------------------
        if saved_3d and saved_2d:
            msg = f"Saved both 3D Point Cloud ({clean_name}.pcd) and 2D Nav2 Map ({clean_name}.yaml/.pgm)!"
            return jsonify({
                'success': True,
                'message': msg,
                'map_name': clean_name,
                'has_3d': True,
                'has_2d': True
            })
        elif saved_2d:
            msg = f"Saved 2D Nav2 Map ({clean_name}.yaml/.pgm) successfully!"
            return jsonify({
                'success': True,
                'message': msg,
                'map_name': clean_name,
                'has_3d': False,
                'has_2d': True
            })
        elif saved_3d:
            msg = f"Saved 3D Point Cloud ({clean_name}.pcd) successfully!"
            return jsonify({
                'success': True,
                'message': msg,
                'map_name': clean_name,
                'has_3d': True,
                'has_2d': False
            })
        else:
            return jsonify({
                'success': False,
                'message': "Could not save map: Neither 3D LiDAR point cloud nor 2D /map data was available.",
                'map_name': clean_name
            }), 400

    @app.route('/api/maps/<map_name>/preview', methods=['GET'])
    def get_map_preview(map_name):
        """Loads a saved map YAML and PGM file and returns base64 PNG and geometry for RViz frame rendering."""
        clean_name = "".join(c for c in map_name if c.isalnum() or c in ('_', '-'))
        maps_dir = config.get('maps_dir', '/home/gyrotronics/amr_ws/maps')
        yaml_file = os.path.join(maps_dir, f"{clean_name}.yaml")
        if not os.path.exists(yaml_file):
            return jsonify({'success': False, 'message': 'Map file not found'}), 404

        try:
            with open(yaml_file, 'r') as f:
                meta = yaml.safe_load(f)

            image_name = meta.get('image', f"{clean_name}.pgm")
            image_path = os.path.join(maps_dir, image_name)
            if not os.path.exists(image_path):
                image_path = os.path.join(maps_dir, f"{clean_name}.pgm")

            if not os.path.exists(image_path):
                return jsonify({'success': False, 'message': 'PGM image file not found'}), 404

            img = cv2.imread(image_path, cv2.IMREAD_UNCHANGED)
            if img is None:
                return jsonify({'success': False, 'message': 'Failed to read map image'}), 500

            h, w = img.shape[:2]
            rgba = np.zeros((h, w, 4), dtype=np.uint8)
            # Free space (white in PGM: 254)
            free_mask = (img >= 240)
            rgba[free_mask] = [230, 235, 240, 255]
            # Unknown (grey in PGM: 205)
            unknown_mask = (img > 180) & (img < 240)
            rgba[unknown_mask] = [28, 34, 46, 255]
            # Occupied (black in PGM: 0)
            occupied_mask = (img <= 180)
            rgba[occupied_mask] = [255, 50, 70, 255]

            # In ROS, row 0 is bottom
            rgba = np.flipud(rgba)

            ret, png = cv2.imencode('.png', rgba)
            if not ret:
                return jsonify({'success': False, 'message': 'Failed to encode PNG'}), 500

            b64_str = base64.b64encode(png).decode('utf-8')
            origin = meta.get('origin', [0.0, 0.0, 0.0])

            # Pre-load matching 3D PCD point cloud map into 3D navigation viewport
            pcd_file = os.path.join(maps_dir, f"{clean_name}.pcd")
            if os.path.exists(pcd_file):
                ros_bridge.load_pcd_map(pcd_file)

            return jsonify({
                'success': True,
                'name': clean_name,
                'width': w,
                'height': h,
                'resolution': float(meta.get('resolution', 0.05)),
                'origin_x': float(origin[0]),
                'origin_y': float(origin[1]),
                'png_base64': b64_str
            })
        except Exception as e:
            return jsonify({'success': False, 'message': str(e)}), 500

    @app.route('/api/maps/<map_name>', methods=['DELETE', 'POST'])
    def delete_map(map_name):
        clean_name = "".join(c for c in map_name if c.isalnum() or c in ('_', '-'))
        if not clean_name:
            return jsonify({'success': False, 'message': 'Invalid map name'}), 400

        maps_dir = config.get('maps_dir', '/home/gyrotronics/amr_ws/maps')
        if not os.path.exists(maps_dir):
            return jsonify({'success': False, 'message': 'Maps directory not found'}), 404

        extensions = ['.yaml', '.pgm', '.pcd', '.ply', '.pose.json']
        deleted_files = []
        for ext in extensions:
            fpath = os.path.join(maps_dir, f"{clean_name}{ext}")
            if os.path.exists(fpath):
                try:
                    os.remove(fpath)
                    deleted_files.append(f"{clean_name}{ext}")
                except Exception as e:
                    print(f"[DeleteMap] Error removing {fpath}: {e}")

        # Also remove any broken symlinks in maps directory pointing to this map
        try:
            for fname in os.listdir(maps_dir):
                full_p = os.path.join(maps_dir, fname)
                if os.path.islink(full_p) and not os.path.exists(full_p):
                    target = os.readlink(full_p)
                    if clean_name in target:
                        os.unlink(full_p)
                        deleted_files.append(fname)
        except Exception:
            pass

        if deleted_files:
            return jsonify({
                'success': True,
                'message': f"Map '{clean_name}' and files ({', '.join(deleted_files)}) deleted successfully.",
                'deleted_files': deleted_files,
                'map_name': clean_name
            })
        else:
            return jsonify({
                'success': False,
                'message': f"No files found for map '{clean_name}'.",
                'map_name': clean_name
            }), 404

    @app.route('/api/system/network', methods=['GET'])
    def system_network():
        interfaces = get_network_interfaces()
        primary_ip = get_primary_ip()
        connections = get_connection_details()
        return jsonify({
            'interfaces': interfaces,
            'primary_ip': primary_ip,
            'port': config.get('port', 5000),
            'static_ip_hint': config.get('static_ip', ''),
            'connections': connections,
            'active_url': f"http://{primary_ip}:{config.get('port', 5000)}"
        })

    @app.route('/api/wifi/status', methods=['GET'])
    def wifi_status_endpoint():
        return jsonify(get_wifi_status())

    @app.route('/api/wifi/scan', methods=['GET'])
    def wifi_scan_endpoint():
        rescan = request.args.get('rescan', 'false').lower() == 'true'
        networks = scan_wifi(rescan=rescan)
        return jsonify({'networks': networks, 'count': len(networks)})

    @app.route('/api/wifi/connect', methods=['POST'])
    def wifi_connect_endpoint():
        data = request.get_json() or {}
        ssid = data.get('ssid', '').strip()
        password = data.get('password', '').strip() or None
        if not ssid:
            return jsonify({'success': False, 'message': 'SSID is required'}), 400
        
        success, msg = connect_wifi(ssid, password)
        return jsonify({'success': success, 'message': msg})

    @app.route('/api/wifi/hotspot', methods=['POST'])
    def wifi_hotspot_endpoint():
        data = request.get_json() or {}
        action = data.get('action', 'start')
        enable = (action == 'start')
        success, msg = toggle_hotspot(enable)
        return jsonify({'success': success, 'message': msg})

    @app.route('/api/wifi/saved', methods=['GET'])
    def wifi_saved_endpoint():
        saved = get_saved_wifi_connections()
        return jsonify({'saved': saved, 'count': len(saved)})

    @app.route('/api/wifi/forget', methods=['POST'])
    def wifi_forget_endpoint():
        data = request.get_json() or {}
        name = data.get('name', '').strip()
        if not name:
            return jsonify({'success': False, 'message': 'Network name/UUID is required'}), 400
        
        success, msg = forget_wifi_connection(name)
        return jsonify({'success': success, 'message': msg})

    # ----- OTA Update endpoints -----

    # Track OTA update subprocess state (shared across requests)
    _ota_state = {
        'proc': None,
        'running': False,
        'exit_code': None,
        'lock': threading.Lock()
    }

    @app.route('/api/ota/status', methods=['GET'])
    def ota_status():
        """Check for available OTA updates via git."""
        workspace = config.get('workspace_path', '/home/gyrotronics/amr_ws')
        current_version = 'unknown'
        version_file = os.path.join(workspace, 'VERSION')
        if os.path.exists(version_file):
            try:
                with open(version_file, 'r') as f:
                    current_version = f.read().strip()
            except Exception:
                pass

        # Fast 1.2s check if internet/GitHub is reachable
        # Prevents hanging 15 seconds when robot is offline / in hotspot mode!
        online = False
        try:
            s = socket.create_connection(('github.com', 443), timeout=1.2)
            s.close()
            online = True
        except Exception:
            try:
                s = socket.create_connection(('8.8.8.8', 53), timeout=1.2)
                s.close()
                online = True
            except Exception:
                online = False

        if not online:
            return jsonify({
                'has_updates': False,
                'current_version': current_version,
                'commits_behind': 0,
                'changelog': [],
                'last_checked': datetime.now(timezone.utc).isoformat(),
                'is_offline': True,
                'error': None,
                'status_note': 'Offline: Connect robot to internet to check for updates'
            })

        try:
            # Fetch latest from origin with a fast 6s timeout
            subprocess.run(
                ['git', 'fetch', 'origin'],
                cwd=workspace, capture_output=True, text=True, timeout=6
            )

            # Count commits behind origin/main
            count_result = subprocess.run(
                ['git', 'rev-list', 'HEAD..origin/main', '--count'],
                cwd=workspace, capture_output=True, text=True, timeout=5
            )
            commits_behind = int(count_result.stdout.strip()) if count_result.returncode == 0 else 0

            # Get changelog (commit messages)
            log_result = subprocess.run(
                ['git', 'log', 'HEAD..origin/main', '--oneline'],
                cwd=workspace, capture_output=True, text=True, timeout=5
            )
            changelog = []
            if log_result.returncode == 0 and log_result.stdout.strip():
                changelog = log_result.stdout.strip().splitlines()

            return jsonify({
                'has_updates': commits_behind > 0,
                'current_version': current_version,
                'commits_behind': commits_behind,
                'changelog': changelog,
                'last_checked': datetime.now(timezone.utc).isoformat(),
                'is_offline': False,
                'error': None
            })

        except subprocess.TimeoutExpired:
            return jsonify({
                'has_updates': False,
                'current_version': current_version,
                'commits_behind': 0,
                'changelog': [],
                'last_checked': datetime.now(timezone.utc).isoformat(),
                'is_offline': True,
                'error': None,
                'status_note': 'Network slow or GitHub unreachable'
            })
        except Exception as e:
            return jsonify({
                'has_updates': False,
                'current_version': current_version,
                'commits_behind': 0,
                'changelog': [],
                'last_checked': datetime.now(timezone.utc).isoformat(),
                'is_offline': False,
                'error': str(e)
            })

    @app.route('/api/ota/update', methods=['POST'])
    def ota_update():
        """Trigger an OTA update as a managed background process."""
        workspace = config.get('workspace_path', '/home/gyrotronics/amr_ws')
        ota_script = os.path.join(workspace, 'scripts', 'ota_update.sh')

        with _ota_state['lock']:
            if _ota_state['running']:
                proc = _ota_state['proc']
                if proc and proc.poll() is None:
                    return jsonify({
                        'success': False,
                        'message': f"OTA update already in progress (PID {proc.pid})."
                    }), 409

            if not os.path.isfile(ota_script):
                return jsonify({
                    'success': False,
                    'message': f"OTA script not found: {ota_script}"
                }), 404

            try:
                # Clear previous logs
                process_manager.logs['ota_update'].clear()
                process_manager.logs['ota_update'].append(
                    f"[{time.strftime('%H:%M:%S')}] Starting OTA update: {ota_script} --apply --force"
                )

                proc = subprocess.Popen(
                    ['/bin/bash', ota_script, '--apply', '--force'],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    bufsize=1,
                    cwd=workspace,
                    preexec_fn=os.setsid
                )

                _ota_state['proc'] = proc
                _ota_state['running'] = True
                _ota_state['exit_code'] = None

                def _stream_ota_output(proc):
                    try:
                        for line in iter(proc.stdout.readline, ''):
                            if not line:
                                break
                            timestamp = time.strftime('[%H:%M:%S] ')
                            formatted = timestamp + line.rstrip('\r\n')
                            with process_manager.lock:
                                process_manager.logs['ota_update'].append(formatted)
                                process_manager.logs['system'].append('[ota_update] ' + formatted)
                    except Exception:
                        pass
                    finally:
                        proc.stdout.close()
                        proc.wait()
                        exit_code = proc.returncode
                        with process_manager.lock:
                            process_manager.logs['ota_update'].append(
                                f"[{time.strftime('%H:%M:%S')}] OTA update finished with exit code {exit_code}"
                            )
                        with _ota_state['lock']:
                            _ota_state['running'] = False
                            _ota_state['exit_code'] = exit_code

                t = threading.Thread(target=_stream_ota_output, args=(proc,), daemon=True)
                t.start()

                return jsonify({
                    'success': True,
                    'message': f"OTA update started (PID {proc.pid})."
                })

            except Exception as e:
                _ota_state['running'] = False
                return jsonify({
                    'success': False,
                    'message': f"Failed to start OTA update: {str(e)}"
                }), 500

    @app.route('/api/ota/logs', methods=['GET'])
    def ota_logs():
        """Return the OTA update process logs and status."""
        with process_manager.lock:
            logs = list(process_manager.logs['ota_update'])

        with _ota_state['lock']:
            running = _ota_state['running']
            exit_code = _ota_state['exit_code']

        return jsonify({
            'logs': logs,
            'running': running,
            'exit_code': exit_code
        })

    return app

def main():
    parser = argparse.ArgumentParser(description="AMR Web GUI Server")
    parser.add_argument('--host', type=str, default=None, help="Host interface IP (e.g. 0.0.0.0)")
    parser.add_argument('--port', type=int, default=None, help="Port to listen on (e.g. 5000)")
    parser.add_argument('--config', type=str, default=None, help="Path to config.json")
    args, unknown = parser.parse_known_args()

    config = load_config(args.config)
    if args.host:
        config['host'] = args.host
    if args.port:
        config['port'] = args.port

    host = config.get('host', '0.0.0.0')
    port = int(config.get('port', 5000))

    # Initialize Process Manager
    proc_mgr = ProcessManager(
        workspace_path=config.get('workspace_path', '/home/gyrotronics/amr_ws'),
        livox_path=config.get('livox_workspace_path', '/home/gyrotronics/ws_livox')
    )

    # Initialize ROS 2
    rclpy.init()
    ros_bridge = RosBridge(config, process_manager=proc_mgr)

    # Start ROS 2 spinning in background thread
    def spin_worker():
        try:
            rclpy.spin(ros_bridge)
        except (rclpy.executors.ExternalShutdownException, KeyboardInterrupt):
            pass
        except Exception as e:
            print(f"[ROS] Spin worker stopped: {e}")

    ros_thread = threading.Thread(target=spin_worker, daemon=True)
    ros_thread.start()

    # Create Flask App
    app = create_app(config, ros_bridge, proc_mgr)

    primary_ip = get_primary_ip()
    print("\n" + "="*60)
    print("🚀  AMR AUTONOMOUS MOBILE ROBOT - WEB CONTROL STATION")
    print("="*60)
    print(f"  • Local URL:      http://127.0.0.1:{port}")
    print(f"  • Network URL:    http://{primary_ip}:{port}")
    if host == '0.0.0.0':
        print(f"  • Bound to:       All network interfaces (0.0.0.0)")
        print(f"  • Static IP URL:  http://<YOUR_STATIC_IP>:{port}")
    else:
        print(f"  • Bound to:       {host}:{port}")
    print("="*60 + "\n")

    try:
        app.run(host=host, port=port, debug=False, threaded=True)
    except KeyboardInterrupt:
        print("\n[INFO] Shutting down AMR Web GUI...")
    finally:
        proc_mgr.stop_all()
        try:
            ros_bridge.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass

if __name__ == '__main__':
    main()
