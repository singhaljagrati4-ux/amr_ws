# Autonomous Mobile Robot (AMR) Navigation & Mapping System

A complete ROS 2 Jazzy workspace for an Autonomous Mobile Robot (AMR) featuring **Livox Mid-360 LiDAR**, **Intel RealSense D435/D455 Camera**, **Arduino 4-Wheel Skid-Steer Controller**, and **Nav2 Autonomous Navigation Stack**.

---

## 🚀 Quick Start Guide

### Step 0: Environment & Port Permissions (One-Time / On Boot)
Ensure your shell is sourced and serial ports have read/write access:
```bash
sudo chmod 666 /dev/ttyACM* /dev/ttyUSB* /dev/arduino 2>/dev/null || true
cd ~/amr_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source ~/ws_livox/install/setup.bash
```

---

### Step 1: Start Robot Base (Terminal 1)
Starts all robot hardware, sensors, and TF coordinate transforms in the background (no duplicate RViz window):

```bash
ros2 launch amr_bringup robot_base.launch.py
```

> **What Starts Automatically by Default:**
> * ✅ **Dual EKF Sensor Fusion (robot_localization)**: Enabled by default (`use_localization:=true`). Fuses wheel linear speed + center IMU yaw/angular rate for clean, skid-resistant TF `odom` ➔ `base_footprint`.
> * ✅ **Motor Hardware & Wheel Odometry**: Connects to `/dev/arduino` (115200 baud) and feeds velocity to EKF.
> * ✅ **Witmotion 9-Axis IMU**: Connects to `/dev/imu` (9600 baud, center-mounted `imu_link`) and publishes `/witmotion/imu` for skid-free heading & angular velocity.
> * ❌ **NMEA GPS Receiver**: Disabled by default indoors (`use_gps:=false`). Can be enabled outdoors with `use_gps:=true` or via standalone launch.
> * ✅ **Livox Mid-360 LiDAR**: Connects to LiDAR, publishes 3D point cloud and 2D `/scan`.
> * ✅ **Intel RealSense Camera**: Streams RGB color `/camera/camera/color/image_raw`, Depth `/camera/camera/depth/image_rect_raw`, and 3D PointCloud `/camera/camera/depth/color/points`.
> * ✅ **Robot State Publisher**: Broadcasts URDF TF transforms (`base_link`, `imu_link`, `gps_link`, `camera_link`, `livox_frame`, wheels).
> * ℹ️ **RViz2**: Disabled by default (`rviz:=false`) so it doesn't open duplicate windows when navigation or mapping is launched. *(To view base sensors standalone without navigation, simply run `ros2 launch amr_bringup robot_base.launch.py rviz:=true`)*.

---

### Step 1.1: Outdoor GPS Usage (Optional)
Since satellite GPS signals do not penetrate building ceilings/walls, GPS is only for outdoor use:
* **Option A (Integrated with Robot Base outdoors):**
  ```bash
  ros2 launch amr_bringup robot_base.launch.py use_gps:=true
  ```
* **Option B (Dedicated Standalone GPS Launch):**
  In a separate terminal:
  ```bash
  ros2 launch amr_localization gps.launch.py
  ```

---

### Step 2: 2D SLAM Mapping (When Creating a New Map)
In a second terminal:
```bash
cd ~/amr_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch amr_bringup mapping.launch.py
```
*(Launches SLAM Toolbox and opens the mapping RViz window).*

1. **Drive the Robot around with Teleop:**
   ```bash
   ros2 run amr_hardware teleop_keyboard
   ```
2. **Save the Map:**
   ```bash
   ros2 run nav2_map_server map_saver_cli -f ~/amr_ws/maps/my_map
   ```
   *(Saves `/home/gyrotronics/amr_ws/maps/my_map.yaml` and `my_map.pgm`).*
3. Stop mapping with `Ctrl + C`.

---

### Step 3: Autonomous Navigation (When Navigating)

#### Terminal 2: Launch Navigation Stack & RViz (No default map locked)
```bash
cd ~/amr_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch amr_bringup navigation.launch.py
```
*(Starts Nav2 path planners, controllers, costmaps, and opens the single RViz navigation window with camera overlay. It will wait for whichever map you open).*

#### Terminal 3: Open Whichever Map You Want
In a third terminal, load your map file:
```bash
cd ~/amr_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch amr_bringup map.launch.py map:=/home/gyrotronics/amr_ws/maps/my_map.yaml
```
*(Replace with any map path, e.g. `map:=/home/gyrotronics/amr_ws/maps/office_map.yaml`).*

* **Set Initial Pose:** In RViz, click the **2D Pose Estimate** button and drag the green arrow on the map to match the robot's physical location.
* **Set Navigation Goal:** Click the **Nav2 Goal** tool and click your target waypoint.
* **Switch Maps Anytime:** To load a different map, simply stop Terminal 3 (`Ctrl + C`) and run `map.launch.py` with your new map file without restarting Terminal 1 or Terminal 2.

---

### Step 4: Standalone Camera Stream (Optional)
If you want to view the RealSense RGB stream in a dedicated lightweight window:
```bash
ros2 run rqt_image_view rqt_image_view /camera/camera/color/image_raw
```

---

## 🏗 System Architecture

```
                  ┌───────────────────────────────┐
                  │    Livox Mid-360 LiDAR        │
                  └──────────────┬────────────────┘
                                 │
                                 ▼
                     [ pointcloud_to_laserscan ]
                                 │
                                 ▼
                             /scan (2D)
                                 │
                                 ▼
  odom ──> base_footprint ──> [ Nav2 Costmaps & Planner ]
    ▲                                │
    │ (Wheel Odometry)               ▼
[ Arduino Motor Bridge ]          /cmd_vel
    ▲                                │
    │                                ▼
4-Wheel Skid-Steer Motors       Motor Hardware
```

---

## ⚙️ Hardware Connections

| Device | Interface / Port | Default Setting | Notes |
| :--- | :--- | :--- | :--- |
| **Arduino Motor Controller** | `/dev/arduino` (USB) | 115200 baud | Dual optical encoder feedback |
| **Witmotion IMU** | `/dev/imu` (USB) | 9600 baud | Mounted center chassis (`imu_link`), publishes `/witmotion/imu` (fused into EKF odometry) |
| **NMEA GPS Receiver** | `/dev/gps` (USB) | 9600 baud | Mounted top rear (`gps_link`), publishes `/fix` (outdoor only) |
| **Livox Mid-360 LiDAR** | Ethernet | 192.168.1.1XX | Configured in `MID360_config.json` |
| **Intel RealSense D435/D455** | USB 3.0 (Blue Port) | High-speed UVC | RGB + Depth + 3D PointCloud |

---

## 🛡️ Low-Obstacle Avoidance
Obstacles lower than the LiDAR plane are protected by:
1. **RealSense 3D Obstacle Layer**: Nav2 local costmap subscribes directly to `/camera/camera/depth/color/points` to mark low obstacles in front of the robot.
2. **Ground Slice Filter**: `pointcloud_to_laserscan` projects points between `0.05m` (5 cm floor clearance) and `1.00m` into `/scan`.

---

## 🛠 Compilation & Build Instructions

To recompile workspace packages after making changes:
```bash
cd ~/amr_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

---

## 🌐 Web GUI Control Station (Python Flask & Browser Access)

A responsive, high-performance web dashboard accessible from any browser (phone, tablet, laptop) using the robot's static or dynamic IP address.

### 🚀 Starting the Web GUI
In a terminal:
```bash
cd ~/amr_ws
./start_web_gui.sh
```
Or via ROS 2 launch:
```bash
ros2 launch amr_web_gui web_gui.launch.py
```

### 📱 Accessing via URL
Open any web browser on a device connected to the same Wi-Fi / network:
```
http://<ROBOT_STATIC_IP>:5000
```
*(For example: `http://192.168.31.192:5000`)*

### ⚙️ Setting a Static IP on the Robot
To assign a permanent static IP to the robot's Wi-Fi or Ethernet:
```bash
cd ~/amr_ws
sudo bash scripts/set_static_ip.sh
```

### ✨ Web GUI Features:
1. **Drive & Teleoperation**:
   - Virtual on-screen Touch/Mouse Joystick
   - Directional D-Pad (Forward, Reverse, Turn, In-place Spin, Stop)
   - Keyboard WASD & Arrow Keys controls
   - Real-time linear & angular speed limit sliders
   - Big Emergency Stop (`E-STOP`) button
2. **Live Vision**:
   - Real-time MJPEG camera stream from `/camera/camera/color/image_raw` with fullscreen toggle
3. **Hardware & Process Control**:
   - Start / Stop **Robot Base** (Arduino, IMU, LiDAR, Camera, GPS)
   - Start / Stop **SLAM 2D Mapping**
   - Start / Stop **Nav2 Autonomous Navigation** with map selection
4. **Interactive 2D Map & Autonomous Navigation**:
   - Live Canvas rendering of `/map` grid and planned global path `/plan`
   - Real-time robot pose indicator (position & heading arrow)
   - Click-to-set **2D Nav Goal** (waypoint navigation)
   - Click-to-set **2D Initial Pose Estimate** (AMCL localization)
   - Pan & Zoom controls
5. **Maps Library**:
   - Save current SLAM map directly from browser to `~/amr_ws/maps/`
   - Browse saved `.yaml` maps and choose which to load
6. **Live Terminal Logs**:
   - Real-time terminal output stream for each background ROS 2 process
7. **Network & IP Diagnostics**:
   - Live status of network interfaces, IP addresses, and static IP configuration

