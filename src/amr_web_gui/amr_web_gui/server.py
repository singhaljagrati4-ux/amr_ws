import os
import sys
import json
import time
import signal
import argparse
import subprocess
import threading
from datetime import datetime, timezone
from flask import Flask, render_template, Response, request, jsonify
from flask_cors import CORS

import rclpy
from amr_web_gui.ros_bridge import RosBridge
from amr_web_gui.process_manager import ProcessManager
from amr_web_gui.network_utils import get_network_interfaces, get_primary_ip, get_connection_details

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
        "cmd_vel_timeout_sec": 0.5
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
    app = Flask(__name__, 
                template_folder=os.path.join(os.path.dirname(__file__), 'templates'),
                static_folder=os.path.join(os.path.dirname(__file__), 'static'))
    CORS(app)

    @app.route('/')
    def index():
        primary_ip = get_primary_ip()
        return render_template(
            'index.html',
            config=config,
            primary_ip=primary_ip,
            port=config.get('port', 5000)
        )

    def generate_video_stream():
        """Yields MJPEG stream from ROS 2 camera frames."""
        while True:
            frame_bytes = ros_bridge.get_jpeg_frame()
            if frame_bytes:
                yield (b'--frame\r\n'
                       b'Content-Type: image/jpeg\r\n\r\n' + frame_bytes + b'\r\n')
            time.sleep(0.04)  # ~25 FPS max to keep network load light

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

    @app.route('/api/telemetry', methods=['GET'])
    def telemetry():
        snap = ros_bridge.get_telemetry_snapshot()
        return jsonify(snap)

    @app.route('/api/map', methods=['GET'])
    def get_map():
        m = ros_bridge.get_map_snapshot()
        p = ros_bridge.get_path_snapshot()
        m['planned_path'] = p
        return jsonify(m)

    @app.route('/api/nav/goal', methods=['POST'])
    def set_nav_goal():
        data = request.get_json(silent=True) or {}
        x = float(data.get('x', 0.0))
        y = float(data.get('y', 0.0))
        yaw = float(data.get('yaw', 0.0))
        ros_bridge.set_nav_goal(x, y, yaw)
        return jsonify({'status': 'ok', 'x': x, 'y': y, 'yaw': yaw})

    # ----- Waypoint Queue endpoints -----

    @app.route('/api/nav/waypoints', methods=['POST'])
    def start_waypoint_mission():
        """
        Start a sequential multi-goal mission.

        Body JSON::

            {
              "waypoints": [
                {"x": 1.0, "y": 2.0, "yaw": 0.0, "label": "Station A"},
                {"x": 3.5, "y": 1.0, "yaw": 1.57, "label": "Station B"}
              ]
            }
        """
        data = request.get_json(silent=True) or {}
        waypoints = data.get('waypoints', [])
        if not waypoints:
            return jsonify({'success': False, 'message': 'No waypoints provided'}), 400
        success = ros_bridge.start_waypoint_mission(waypoints)
        if success:
            return jsonify({'success': True, 'message': f'Mission started with {len(waypoints)} waypoints.'})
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

    @app.route('/api/nav/initial_pose', methods=['POST'])
    def set_initial_pose():
        data = request.get_json(silent=True) or {}
        x = float(data.get('x', 0.0))
        y = float(data.get('y', 0.0))
        yaw = float(data.get('yaw', 0.0))
        ros_bridge.set_initial_pose(x, y, yaw)
        return jsonify({'status': 'ok', 'x': x, 'y': y, 'yaw': yaw})

    @app.route('/api/processes', methods=['GET'])
    def get_processes():
        status = process_manager.get_status()
        return jsonify(status)

    @app.route('/api/processes/<name>/start', methods=['POST'])
    def start_process(name):
        args = request.get_json(silent=True) or {}
        success, msg = process_manager.start_process(name, args)
        return jsonify({'success': success, 'message': msg})

    @app.route('/api/processes/<name>/stop', methods=['POST'])
    def stop_process(name):
        success, msg = process_manager.stop_process(name)
        return jsonify({'success': success, 'message': msg})

    @app.route('/api/processes/<name>/logs', methods=['GET'])
    def get_process_logs(name):
        max_lines = int(request.args.get('lines', 100))
        logs = process_manager.get_logs(name, max_lines)
        return jsonify({'name': name, 'logs': logs})

    @app.route('/api/maps', methods=['GET'])
    def list_maps():
        maps_dir = config.get('maps_dir', '/home/gyrotronics/amr_ws/maps')
        map_files = []
        if os.path.exists(maps_dir):
            for file in os.listdir(maps_dir):
                if file.endswith('.yaml'):
                    base_name = file[:-5]
                    pgm_exists = os.path.exists(os.path.join(maps_dir, f"{base_name}.pgm"))
                    fpath = os.path.join(maps_dir, file)
                    mtime = os.path.getmtime(fpath)
                    map_files.append({
                        'name': base_name,
                        'yaml_file': file,
                        'path': fpath,
                        'has_pgm': pgm_exists,
                        'modified': time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(mtime))
                    })
        map_files.sort(key=lambda x: x['modified'], reverse=True)
        return jsonify({'maps': map_files, 'directory': maps_dir})

    @app.route('/api/maps/save', methods=['POST'])
    def save_map():
        data = request.get_json(silent=True) or {}
        map_name = data.get('name', f"map_{int(time.time())}")
        # Clean map name
        clean_name = "".join(c for c in map_name if c.isalnum() or c in ('_', '-'))
        success, msg = process_manager.start_process('map_saver', {'name': clean_name})
        return jsonify({'success': success, 'message': msg, 'map_name': clean_name})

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

        try:
            # Fetch latest from origin
            subprocess.run(
                ['git', 'fetch', 'origin'],
                cwd=workspace, capture_output=True, text=True, timeout=15
            )

            # Count commits behind origin/main
            count_result = subprocess.run(
                ['git', 'rev-list', 'HEAD..origin/main', '--count'],
                cwd=workspace, capture_output=True, text=True, timeout=10
            )
            commits_behind = int(count_result.stdout.strip()) if count_result.returncode == 0 else 0

            # Get changelog (commit messages)
            log_result = subprocess.run(
                ['git', 'log', 'HEAD..origin/main', '--oneline'],
                cwd=workspace, capture_output=True, text=True, timeout=10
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
                'error': None
            })

        except subprocess.TimeoutExpired:
            return jsonify({
                'has_updates': False,
                'current_version': current_version,
                'commits_behind': 0,
                'changelog': [],
                'last_checked': datetime.now(timezone.utc).isoformat(),
                'error': 'Git fetch timed out'
            })
        except Exception as e:
            return jsonify({
                'has_updates': False,
                'current_version': current_version,
                'commits_behind': 0,
                'changelog': [],
                'last_checked': datetime.now(timezone.utc).isoformat(),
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

    # Initialize ROS 2
    rclpy.init()
    ros_bridge = RosBridge(config)

    # Initialize Process Manager
    proc_mgr = ProcessManager(
        workspace_path=config.get('workspace_path', '/home/gyrotronics/amr_ws'),
        livox_path=config.get('livox_workspace_path', '/home/gyrotronics/ws_livox')
    )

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
        ros_bridge.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
