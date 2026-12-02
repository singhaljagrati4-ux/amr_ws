# Autonomous Mobile Robot (AMR) Navigation & Mapping System

A production-ready ROS 2 Jazzy workspace for an Autonomous Mobile Robot (AMR) featuring **Livox Mid-360 LiDAR**, **Intel RealSense D435/D455 Camera**, **Arduino/Teensy 4-Wheel Skid-Steer Controller**, **Witmotion 9-Axis IMU**, **NMEA GPS Receiver**, and **Nav2 Autonomous Navigation Stack** with a real-time **Web GUI Control Dashboard**.

---

## 🚀 Quick Start Guide

### Step 0: Environment & Port Permissions (Run in Every Terminal)
Ensure serial devices have proper permissions and ROS 2 workspaces are sourced:
```bash
sudo chmod 666 /dev/ttyACM* /dev/ttyUSB* /dev/arduino /dev/imu /dev/gps 2>/dev/null || true
cd ~/amr_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source ~/ws_livox/install/setup.bash
```

---

### Step 1: Start Robot Base (Hardware & Sensors)
Starts the motor controller, Witmotion IMU, Livox Mid-360 LiDAR, RealSense camera, and URDF coordinate transforms (`robot_state_publisher`):

```bash
# Standard 2D base bringup (Indoors, EKF odometry enabled, RViz off)
ros2 launch amr_bringup robot_base.launch.py

# Standalone sensor preview with RViz
ros2 launch amr_bringup robot_base.launch.py rviz:=true

# Outdoor mode with GPS receiver enabled
ros2 launch amr_bringup robot_base.launch.py use_gps:=true
```

> **Default Hardware Behaviors:**
> * ✅ **Motor Hardware & Wheel Odometry**: Connects to `/dev/arduino` (115200 baud) and publishes `/odom` and `/actual_vel`.
> * ✅ **Witmotion 9-Axis IMU**: Connects to `/dev/imu` (9600 baud, center-mounted `imu_link`) and publishes `/witmotion/imu` for yaw heading & angular velocity.
> * ✅ **Livox Mid-360 LiDAR**: Publishes native timestamped packets (`/livox/lidar`) and filtered 2D laser scan (`/scan`).
> * ✅ **Intel RealSense Camera**: Streams RGB color, Depth, and 3D Obstacle PointCloud.
> * ✅ **Robot State Publisher**: Broadcasts URDF TF transforms (`base_footprint` ➔ `base_link` ➔ sensors & wheels).
> * ✅ **LiDAR & Odometry Mode**: `xfer_format:=auto` (PointCloud2 for direct Nav2 `/scan` generation and active wheel odometry TF; automatically switches format when FAST-LIO is active).

---

### Step 2: 3D LiDAR SLAM Mapping (FAST-LIO2 Point Cloud)
When mapping a new environment in full 3D:

```bash
# Terminal 1: Robot Base (xfer_format:=1 for FAST-LIO LiDAR packets)
ros2 launch amr_bringup robot_base.launch.py xfer_format:=1

# Terminal 2: FAST-LIO2 3D Mapping & 3D RViz
ros2 launch amr_bringup mapping.launch.py

# Terminal 3: Keyboard Teleop (Drive robot around)
ros2 run amr_hardware teleop_keyboard
```
*(Alternatively, you can click **Start Mapping** and drive via joystick directly in the Web GUI).*

**Save Map (Single Command or Web GUI):**
```bash
# Save with custom name:
bash ~/amr_ws/save_map.sh my_map
```
*(Or in the Web GUI under **Maps & Missions** ➔ type a map name ➔ click **Save to Disk** to save both automatically).*

Outputs saved to `/home/gyrotronics/amr_ws/maps/`:
- `my_map.pcd` (3D point cloud)
- `my_map.ply` (3D mesh / viewer format)
- `my_map.yaml` & `my_map.pgm` (2D Nav2 occupancy grid)
- `my_map.pose.json` (robot home / dock coordinates)

> **Note (Optional 2D SLAM):** To run legacy 2D SLAM Toolbox mapping instead, simply pass `mapping_mode:=2d`:
> ```bash
> ros2 launch amr_bringup mapping.launch.py mapping_mode:=2d
> ros2 run nav2_map_server map_saver_cli -f ~/amr_ws/maps/my_map
> ```

---

### Step 3: Autonomous Navigation (Nav2)
Run autonomous path planning, costmaps, localization, and 3D point cloud map visualization (`/Laser_map`) in RViz:

#### Option A: Separate Map Terminal (Recommended)
Run localization (`map_server`, `amcl`) and the 3D point cloud map server (`pcd_map_server`) in a dedicated terminal so you can swap or restart maps independently of Nav2:

```bash
# Terminal 1: Robot Base (hardware, IMU, Livox LiDAR, /scan)
ros2 launch amr_bringup robot_base.launch.py

# Terminal 2: Map Server + AMCL + 3D PCD Map Server (pass map name, .yaml, or full path; auto-loads latest map if omitted)
ros2 launch amr_bringup map.launch.py map:=map_3

# Terminal 3: Nav2 Stack & RViz (waits for map from Terminal 2; load_map defaults to false)
ros2 launch amr_bringup navigation.launch.py
```

#### Option B: Single-Command Combined Launch
Load the 2D occupancy map, AMCL, matching 3D `.pcd` cloud, Nav2, and RViz together:
```bash
# Loads map_3.yaml + auto-resolves map_3.pcd (or pass map:=/home/gyrotronics/amr_ws/maps/map_3.yaml)
ros2 launch amr_bringup navigation.launch.py load_map:=true map:=map_3
```

* **Map & 3D PCD Auto-Resolution:** Passing `map:=<name>` (e.g. `map:=map_3`), `map:=<name>.yaml`, or a full path automatically resolves `~/amr_ws/maps/<name>.yaml` and pairs it with `~/amr_ws/maps/<name>.pcd` for RViz (`Dense_3D_PointCloud_Map` on `/Laser_map`). Override the cloud explicitly with `pcd_file:=/path/to/cloud.pcd` if needed.
* **Set Initial Pose:** In RViz, click **2D Pose Estimate** and align the green arrow to the robot's physical position.
* **Send Goal:** Click **Nav2 Goal** on the target destination on the map.
* **Switch Maps:** Stop Terminal 2 (`Ctrl + C`) and launch `ros2 launch amr_bringup map.launch.py map:=<other_map>` without restarting the robot base or Nav2.

---

### Step 4: 3D Volumetric OctoMap (Optional)
To generate a 3D volumetric voxel grid alongside FAST-LIO:

```bash
# Launch FAST-LIO 3D Mapping with OctoMap enabled
ros2 launch amr_bringup mapping.launch.py use_octomap:=true

# Or launch standalone OctoMap server on an active point cloud
ros2 launch amr_bringup octomap.launch.py
```
*(Visualizes 3D occupancy voxels on `/octomap_full` and 2D floor projection on `/projected_map`).*

---

## 🌐 Web GUI Control Station

A responsive browser-based mission control dashboard accessible from any phone, tablet, or laptop on the local network.

### Accessing the Web GUI
Open any browser connected to the same Wi-Fi / Hotspot:
```
http://<ROBOT_IP>:5000
```
*(Default static IP or local IP displayed on boot, e.g. `http://192.168.31.192:5000`).*

### Managing the GUI Service
The Web GUI runs automatically on system boot via systemd:
```bash
# Check service status
systemctl status amr-web-gui.service

# Restart GUI service after updates
bash ~/amr_ws/restart_gui.sh

# Or start manually in foreground
bash ~/amr_ws/start_web_gui.sh
```

### ✨ Web GUI Features
1. **Teleoperation & Safety Interlock:**
   - On-screen touch joystick, directional D-pad, and WASD keyboard control.
   - Real-time speed and acceleration limit sliders.
   - **Emergency Stop System:** Prominent `E-STOP` button. Inhibits motor velocity commands when hardware or software e-stop is triggered. Clearable via **Release E-Stop**.
2. **Interactive 2D & 3D Visualizer:**
   - Real-time 2D canvas rendering of `/map` and planned path `/plan`.
   - Click-to-set **2D Nav Goal** and **2D Initial Pose Estimate**.
   - 3D LiDAR point cloud viewer (Three.js OrbitControls) with zero-leak VRAM texture caching and WebGL auto-recovery.
3. **Unified Map Management:**
   - 1-click **Save to Disk**: Automatically captures both 3D Point Cloud (`.pcd` / `.ply`) and 2D Nav2 Map (`.yaml` / `.pgm`).
   - Saved Map Library table with `3D PCD` and `2D Nav` badges, map preview, and 1-click Nav2 map loader.
4. **Process Management:**
   - One-click Start / Stop for Robot Base, 3D SLAM Mapping, and Nav2 Navigation.
   - Real-time streaming terminal logs for background ROS 2 processes.
5. **Waypoints & Missions:**
   - Multi-point waypoint queue with dwell times, looping, and pause/resume.
6. **Live Camera Vision:**
   - Real-time low-latency MJPEG color stream from `/camera/camera/color/image_raw`.

---

## 🛠 Helper & Utility Scripts

| Script | Purpose |
| :--- | :--- |
| `start_web_gui.sh` | Launches Web GUI server directly in foreground |
| `restart_gui.sh` | Rebuilds `amr_web_gui` and restarts the background web service |
| `connect_wifi.sh` | Connects robot to a specified Wi-Fi network |
| `hotspot_on.sh` | Activates robot's onboard Wi-Fi hotspot mode |
| `hotspot_off.sh` | Disables hotspot mode and reconnects to local Wi-Fi |
| `scripts/set_static_ip.sh` | Configures a permanent static IP address on Ethernet/Wi-Fi |
| `save_map.sh` | Saves both 3D (.pcd/.ply) and 2D (.yaml/.pgm) maps in one command |
| `scripts/update_udev_rules.sh` | Configures persistent `/dev/arduino`, `/dev/imu`, and `/dev/gps` symlinks |
| `scripts/save_3d_map.sh` | Triggers FAST-LIO service to save 3D point cloud map to `.pcd` |
| `scripts/ota_update.sh` | Git-based over-the-air firmware/software update manager |

---

## ⚙️ Hardware Connections & Port Mapping

| Device | Linux Port / Symlink | Baudrate / Interface | Notes |
| :--- | :--- | :--- | :--- |
| **Arduino/Teensy Controller** | `/dev/arduino` (`ttyACM0`) | 115200 baud | 4-wheel stepper skid-steer & optical encoders |
| **Witmotion IMU** | `/dev/imu` (`ttyUSB0`) | 9600 baud | 9-axis IMU mounted center chassis (`imu_link`) |
| **NMEA GPS Receiver** | `/dev/gps` (`ttyUSB1`) | 9600 baud | Top rear mounted (`gps_link`), outdoor navigation |
| **Livox Mid-360 LiDAR** | Ethernet | 192.168.1.1XX | 360° LiDAR, configured in `MID360_config.json` |
| **Intel RealSense D435/D455** | USB 3.0 | High-speed UVC | RGB + Depth + 3D Obstacle Layer PointCloud |

---

## 🛠 Compilation & Build Instructions

To build or recompile packages:
```bash
cd ~/amr_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```
*(To build a single package, use `colcon build --packages-select <package_name> --symlink-install`).*
