import subprocess
import os
import signal
import threading
import time
from collections import deque

class ProcessManager:
    def __init__(self, workspace_path="/home/gyrotronics/amr_ws", livox_path="/home/gyrotronics/ws_livox"):
        self.workspace_path = workspace_path
        self.livox_path = livox_path
        self.processes = {}
        self.logs = {
            'robot_base': deque(maxlen=400),
            'mapping': deque(maxlen=400),
            'navigation': deque(maxlen=400),
            'map_saver': deque(maxlen=400),
            'system': deque(maxlen=400),
            'ota_update': deque(maxlen=400)
        }
        self.lock = threading.Lock()

    def _build_env_command(self, cmd):
        """Wraps command in a bash subshell sourcing ROS 2 and workspace overlays."""
        source_cmds = [
            "source /opt/ros/jazzy/setup.bash",
            f"[ -f {self.workspace_path}/install/setup.bash ] && source {self.workspace_path}/install/setup.bash",
            f"[ -f {self.livox_path}/install/setup.bash ] && source {self.livox_path}/install/setup.bash"
        ]
        full_env = " && ".join(source_cmds) + " && " + cmd
        return full_env

    def _stream_output(self, name, proc):
        """Reads stdout/stderr asynchronously and stores into log buffer."""
        try:
            for line in iter(proc.stdout.readline, ''):
                if not line:
                    break
                timestamp = time.strftime("[%H:%M:%S] ")
                formatted = timestamp + line.rstrip('\r\n')
                with self.lock:
                    if name in self.logs:
                        self.logs[name].append(formatted)
                    self.logs['system'].append(f"[{name}] " + formatted)
        except Exception:
            pass
        finally:
            proc.stdout.close()
            proc.wait()
            with self.lock:
                exit_code = proc.returncode
                self.logs[name].append(f"[{time.strftime('%H:%M:%S')}] Process '{name}' exited with code {exit_code}")
                if name in self.processes and self.processes[name]['proc'] == proc:
                    self.processes[name]['running'] = False
                    self.processes[name]['exit_code'] = exit_code

    def start_process(self, name, cmd_args):
        """
        Starts a managed process if not already running.
        name: 'robot_base', 'mapping', 'navigation', or 'map_saver'
        """
        with self.lock:
            if name in self.processes and self.processes[name]['running']:
                # Verify if process is indeed alive
                proc = self.processes[name]['proc']
                if proc.poll() is None:
                    return False, f"Process '{name}' is already running (PID {proc.pid})."

            cmd_str = ""
            if name == 'robot_base':
                use_gps = cmd_args.get('use_gps', 'false')
                use_camera = cmd_args.get('use_camera', 'true')
                use_livox = cmd_args.get('use_livox', 'true')
                use_witmotion = cmd_args.get('use_witmotion', 'true')
                use_hardware = cmd_args.get('use_hardware', 'true')
                publish_tf = cmd_args.get('publish_tf', 'auto')
                xfer_format = cmd_args.get('xfer_format', 'auto')
                cmd_str = (
                    f"ros2 launch amr_bringup robot_base.launch.py "
                    f"rviz:=false "
                    f"use_gps:={use_gps} "
                    f"use_camera:={use_camera} "
                    f"use_livox:={use_livox} "
                    f"use_witmotion:={use_witmotion} "
                    f"use_hardware:={use_hardware} "
                    f"publish_tf:={publish_tf} "
                    f"xfer_format:={xfer_format}"
                )

            elif name == 'mapping':
                cmd_str = "ros2 launch amr_bringup mapping.launch.py rviz:=false"

            elif name == 'navigation':
                map_file = cmd_args.get('map', f"{self.workspace_path}/maps/my_map.yaml")
                # Automatically resolve the matching 3D PCD point cloud map file
                base_name, _ = os.path.splitext(map_file)
                pcd_candidate = f"{base_name}.pcd"
                if not os.path.exists(pcd_candidate):
                    pcd_candidate = f"{self.workspace_path}/maps/my_pointcloud_map.pcd"

                # Navigation stack with autostart, loaded 2D map, and matching 3D PCD map
                cmd_str = (
                    f"ros2 launch amr_bringup navigation.launch.py "
                    f"rviz:=false "
                    f"load_map:=true "
                    f"use_pcd_map:=true "
                    f"map:='{map_file}' "
                    f"pcd_file:='{pcd_candidate}'"
                )

            elif name == 'map_saver':
                map_name = cmd_args.get('name', f"map_{int(time.time())}")
                map_path = f"{self.workspace_path}/maps/{map_name}"
                cmd_str = f"ros2 run nav2_map_server map_saver_cli -f '{map_path}'"

            else:
                return False, f"Unknown process name: '{name}'"

            full_cmd = self._build_env_command(cmd_str)
            self.logs[name].append(f"[{time.strftime('%H:%M:%S')}] Starting: {cmd_str}")

            try:
                # Use os.setsid so process group can be killed together
                proc = subprocess.Popen(
                    ["/bin/bash", "-c", full_cmd],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    bufsize=1,
                    preexec_fn=os.setsid
                )

                self.processes[name] = {
                    'proc': proc,
                    'pid': proc.pid,
                    'start_time': time.time(),
                    'running': True,
                    'cmd': cmd_str,
                    'exit_code': None
                }

                # Start background log consumer thread
                t = threading.Thread(target=self._stream_output, args=(name, proc), daemon=True)
                t.start()

                return True, f"Started '{name}' (PID {proc.pid})"
            except Exception as e:
                return False, f"Failed to start '{name}': {str(e)}"

    def _find_system_pid(self, name):
        """Finds any externally launched process matching this component."""
        launch_files = {
            'robot_base': 'robot_base.launch.py',
            'mapping': 'mapping.launch.py',
            'navigation': 'navigation.launch.py'
        }
        target = launch_files.get(name)
        if not target:
            return None
        try:
            out = subprocess.check_output(['pgrep', '-f', target], text=True).strip()
            pids = [int(p) for p in out.splitlines() if p.strip()]
            current_pid = os.getpid()
            valid_pids = [p for p in pids if p != current_pid]
            return valid_pids[0] if valid_pids else None
        except Exception:
            return None

    def stop_process(self, name):
        """Stops a running process gracefully using SIGINT/SIGTERM."""
        with self.lock:
            proc_info = self.processes.get(name)

        if proc_info and proc_info.get('proc'):
            proc = proc_info['proc']
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
                for _ in range(25):
                    if proc.poll() is not None:
                        break
                    time.sleep(0.1)
                if proc.poll() is None:
                    os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                    time.sleep(0.5)
                if proc.poll() is None:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
            proc_info['running'] = False

        # Cleanup any lingering system processes matching this component
        launch_files = {
            'robot_base': 'robot_base.launch.py',
            'mapping': 'mapping.launch.py',
            'navigation': 'navigation.launch.py'
        }
        target = launch_files.get(name)
        if target:
            try:
                subprocess.run(['pkill', '-f', target], check=False)
            except Exception:
                pass

        # Ensure child nodes that sometimes hang on SIGINT (e.g. fastlio_mapping, pcd_map_server) are cleaned up
        extra_patterns = {
            'mapping': ['fastlio_mapping', 'async_slam_toolbox_node'],
            'navigation': ['pcd_map_server']
        }
        for pat in extra_patterns.get(name, []):
            try:
                subprocess.run(['pkill', '-TERM', '-f', pat], check=False)
                time.sleep(0.2)
                subprocess.run(['pkill', '-KILL', '-f', pat], check=False)
            except Exception:
                pass

        return True, f"Stopped '{name}' successfully."

    def is_running(self, name):
        """Returns True if the specified process is actively running."""
        with self.lock:
            if name in self.processes:
                proc = self.processes[name].get('proc')
                if proc is not None and proc.poll() is None:
                    return True
        return self._find_system_pid(name) is not None

    def get_status(self):
        """Returns the current status of all processes."""
        status = {}
        with self.lock:
            for name in ['robot_base', 'mapping', 'navigation', 'map_saver']:
                is_alive = False
                pid = None
                uptime = 0
                exit_code = None

                if name in self.processes and self.processes[name].get('proc'):
                    info = self.processes[name]
                    is_alive = (info['proc'].poll() is None)
                    if is_alive:
                        pid = info['pid']
                        uptime = int(time.time() - info.get('start_time', time.time()))
                    else:
                        exit_code = info['proc'].returncode

                if not is_alive:
                    sys_pid = self._find_system_pid(name)
                    if sys_pid:
                        is_alive = True
                        pid = sys_pid
                        uptime = 60

                status[name] = {
                    'running': is_alive,
                    'pid': pid,
                    'uptime_sec': uptime,
                    'exit_code': exit_code
                }
        return status

    def get_logs(self, name, max_lines=100):
        """Returns the latest lines of logs for a process or system."""
        with self.lock:
            buffer = self.logs.get(name, self.logs['system'])
            return list(buffer)[-max_lines:]

    def stop_all(self):
        """Emergency stop of all managed processes."""
        for name in list(self.processes.keys()):
            self.stop_process(name)
