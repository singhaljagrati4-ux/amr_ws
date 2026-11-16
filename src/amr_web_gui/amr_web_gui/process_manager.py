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
                cmd_str = (
                    f"ros2 launch amr_bringup robot_base.launch.py "
                    f"rviz:=false "
                    f"use_gps:={use_gps} "
                    f"use_camera:={use_camera} "
                    f"use_livox:={use_livox} "
                    f"use_witmotion:={use_witmotion} "
                    f"use_hardware:={use_hardware}"
                )

            elif name == 'mapping':
                cmd_str = "ros2 launch amr_bringup mapping.launch.py rviz:=false"

            elif name == 'navigation':
                map_file = cmd_args.get('map', f"{self.workspace_path}/maps/my_map.yaml")
                # Navigation stack with autostart and loaded map
                cmd_str = (
                    f"ros2 launch amr_bringup navigation.launch.py "
                    f"rviz:=false "
                    f"load_map:=true "
                    f"map:='{map_file}'"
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

    def stop_process(self, name):
        """Stops a running process gracefully using SIGINT/SIGTERM."""
        with self.lock:
            if name not in self.processes or not self.processes[name]['running']:
                return False, f"Process '{name}' is not currently running."

            proc_info = self.processes[name]
            proc = proc_info['proc']

        try:
            # Send SIGINT first for ROS 2 nodes to shutdown cleanly
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            
            # Wait up to 3 seconds for graceful shutdown
            for _ in range(30):
                if proc.poll() is not None:
                    break
                time.sleep(0.1)

            # If still alive, terminate firmly
            if proc.poll() is None:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                time.sleep(0.5)

            if proc.poll() is None:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)

            proc_info['running'] = False
            return True, f"Stopped '{name}' successfully."
        except Exception as e:
            return False, f"Error stopping '{name}': {str(e)}"

    def get_status(self):
        """Returns the current status of all processes."""
        status = {}
        with self.lock:
            for name in ['robot_base', 'mapping', 'navigation', 'map_saver']:
                if name in self.processes:
                    info = self.processes[name]
                    is_alive = (info['proc'].poll() is None) if info.get('proc') else False
                    uptime = int(time.time() - info['start_time']) if is_alive else 0
                    status[name] = {
                        'running': is_alive,
                        'pid': info['pid'] if is_alive else None,
                        'uptime_sec': uptime,
                        'exit_code': info['proc'].returncode if not is_alive else None
                    }
                else:
                    status[name] = {
                        'running': False,
                        'pid': None,
                        'uptime_sec': 0,
                        'exit_code': None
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
