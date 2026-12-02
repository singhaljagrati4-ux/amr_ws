# `amr_ws` Code & Architecture Flow

This document describes how the ROS 2 Jazzy workspace (`/home/gyrotronics/amr_ws`) is structured, what each package under `src/` does, and how data, transforms (TF), and commands flow across the system.

---

## 1. High-Level Package Map

| Package | Folder | Primary Role |
| :--- | :--- | :--- |
| **`amr_description`** | `src/amr_description` | Robot URDF/Xacro geometry, wheel kinematics layout, and sensor frame offsets. |
| **`amr_hardware`** | `src/amr_hardware` | Teensy/Arduino serial motor bridge (`/cmd_vel` → motors), hardware E-stop/alarm interlock, and IMU-fused wheel odometry (`/odom`). |
| **`witmotion_ros2`** | `src/witmotion_ros2` | Serial driver for the Witmotion 9-axis IMU publishing `/witmotion/imu`. |
| **`fast_lio`** | `src/FAST_LIO_ROS2` | 3D LiDAR-Inertial SLAM (`fastlio_mapping`) and Livox `CustomMsg` → `PointCloud2` converter (`livox_to_pc2_node`). |
| **`amr_localization`** | `src/amr_localization` | NMEA GPS serial driver (`/fix`) and `robot_localization` dual-EKF + `navsat_transform` sensor fusion. |
| **`amr_navigation`** | `src/amr_navigation` | 3D-to-2D `LaserScan` converter (`/scan`), Nav2 parameter & behavior-tree configuration, and sequential waypoint mission runner. |
| **`amr_bringup`** | `src/amr_bringup` | Master launch files (`robot_base`, `mapping`, `map`, `navigation`, `amr_system`), 3D `.pcd` map server, and `.pcd` → `.ply` / 2D `.yaml`+`.pgm` utilities. |
| **`amr_web_gui`** | `src/amr_web_gui` | Flask web dashboard (`:5000`), in-process ROS 2 bridge (`amr_web_gui_node`), and launch process supervisor. |

*(External workspace dependency: `ws_livox` provides `livox_ros_driver2` for the Livox Mid-360 LiDAR.)*

---

## 2. End-to-End Code & Data Flow

```mermaid
flowchart TD
    subgraph UI["User & Orchestration"]
        GUI["amr_web_gui (Flask + RosBridge + ProcessManager)"]
        BRINGUP["amr_bringup (Master Launchers & Map Utils)"]
    end

    subgraph HW["Hardware, Sensors & Robot Model"]
        DESC["amr_description (URDF + robot_state_publisher)"]
        MOT["amr_hardware (motor_bridge_node + wheel_odometry_node)"]
        IMU["witmotion_ros2 (witmotion_node)"]
        LIVOX["livox_ros_driver2 (external ws_livox)"]
        CAM["realsense2_camera"]
        GPS["amr_localization gps.launch (nmea_serial_driver)"]
    end

    subgraph PROC["Conversion, SLAM & Localization"]
        PC2["fast_lio: livox_to_pc2_node"]
        SCAN["amr_navigation: pointcloud_to_laserscan"]
        FLIO["fast_lio: fastlio_mapping (3D SLAM)"]
        SLAM2D["slam_toolbox (Optional 2D SLAM)"]
        EKF["amr_localization: Dual EKF + navsat_transform"]
        MAPS["amr_bringup: map_server, AMCL, pcd_map_server"]
    end

    subgraph NAV["Autonomous Navigation"]
        NAV2["Nav2 Stack (amr_navigation params & BT)"]
        WP["amr_navigation: waypoint_navigator"]
    end

    GUI -->|"Spawns / stops launches"| BRINGUP
    GUI -->|"/cmd_vel, /gui/estop, /initialpose, NavigateToPose"| NAV2
    GUI -->|"/cmd_vel, /gui/estop"| MOT

    BRINGUP --> DESC
    BRINGUP --> MOT
    BRINGUP --> IMU
    BRINGUP --> LIVOX
    BRINGUP --> CAM
    BRINGUP --> GPS

    LIVOX -->|"/livox/lidar, /livox/imu"| FLIO
    LIVOX -->|"/livox/lidar"| PC2
    PC2 -->|"/livox/lidar_pc2"| SCAN
    SCAN -->|"/scan"| SLAM2D
    SCAN -->|"/scan"| MAPS
    SCAN -->|"/scan"| NAV2

    MOT -->|"/actual_vel, /teensy/status"| GUI
    MOT -->|"/odom, /joint_states, TF: odom->base_footprint"| EKF
    IMU -->|"/witmotion/imu"| MOT
    IMU -->|"/witmotion/imu"| EKF
    GPS -->|"/fix"| EKF

    FLIO -->|"/cloud_registered, /Laser_map, /Odometry, TF: odom->base_footprint"| GUI
    FLIO -->|"save /map_save -> .pcd -> pcd_to_2d_map"| MAPS

    MAPS -->|"/map, /Laser_map, TF: map->odom"| NAV2
    NAV2 -->|"/cmd_vel"| MOT
    WP -->|"NavigateToPose"| NAV2
```

---

## 3. Package-by-Package Details

### 3.1 `amr_description`
* **Key file:** `src/amr_description/urdf/amr.urdf.xacro`
* **Purpose:** Defines the physical chassis (`0.35 m × 0.22 m × 0.22 m`, `0.04 m` ground clearance), 4 continuous wheel links (`front_left`, `front_right`, `rear_left`, `rear_right`, radius `0.075 m`, track width `0.30 m`), and sensor transforms:
  * `base_footprint` → `base_link`
  * `base_link` → `livox_frame` (yaw `-90°`)
  * `base_link` → `camera_link` (front)
  * `base_link` → `imu_link` (chassis center)
  * `base_link` → `gps_link` (top rear)
* **Runtime consumer:** `robot_state_publisher` inside `amr_bringup`.

### 3.2 `amr_hardware`
* **Launch:** `src/amr_hardware/launch/hardware.launch.py`
* **Nodes:**
  * **`arduino_serial_bridge`** (`amr_hardware/motor_bridge_node.py`, class `ArduinoSerialBridge`)
    * Connects to `/dev/arduino` at `115200` baud.
    * **Subscribes:** `/cmd_vel` (`Twist`), `/gui/estop` (`Bool`).
    * **Enforces safety interlock:** Reads Teensy feedback (`EM` hardware E-stop, `ALM1`–`ALM4` motor driver alarms) and blocks motion when any fault is active; also runs automatic stall detection & motor restart recovery.
    * **Publishes:** `/actual_vel` (`Twist`), `/arduino/raw_feedback` (`Twist`), `/teensy/emergency` (`Bool`), `/teensy/driver_alarm` (`Bool`), `/teensy/status` (`String`), `/diagnostics` (`DiagnosticArray`).
  * **`wheel_odometry_node`** (`amr_hardware/wheel_odometry_node.py`, class `WheelOdometryNode`)
    * **Subscribes:** `/actual_vel` (`Twist`), `/witmotion/imu` (`Imu`), `/Odometry` (`Odometry` from FAST-LIO2).
    * **Publishes:** `/odom` (`Odometry`) and `/joint_states` (`JointState`) at `50 Hz`.
    * **TF rule:** Broadcasts `odom → base_footprint` unless `publish_tf` is `false` (e.g., when EKF is active) or FAST-LIO2 `/Odometry` is actively publishing.
  * **`teleop_keyboard`** (`amr_hardware/teleop_keyboard.py`): CLI keyboard teleoperation publishing `/cmd_vel`.

### 3.3 `witmotion_ros2`
* **Launch & Config:** `src/witmotion_ros2/launch/witmotion.launch.py`, `src/witmotion_ros2/config/witmotion.yaml`
* **Node:** `witmotion_node` (`src/witmotion_node.cpp`, class `WITMotionNode`)
* **Purpose:** Reads `0x55` binary packets from `/dev/imu` (`9600` baud) at `50 Hz` (`frame_id: imu_link`) and publishes `/witmotion/imu` (plus `/witmotion/magnetometer`, `/witmotion/barometer`, `/witmotion/orientation`, etc.).

### 3.4 `fast_lio` (`src/FAST_LIO_ROS2/`)
* **Launch & Config:** `src/FAST_LIO_ROS2/launch/mapping.launch.py`, `src/FAST_LIO_ROS2/config/mid360.yaml`
* **Nodes:**
  * **`livox_to_pointcloud2`** (`src/livox_to_pc2.cpp`, executable `livox_to_pc2_node`): Launched by `robot_base.launch.py` to convert Livox `CustomMsg` (`/livox/lidar`) to `sensor_msgs/PointCloud2` (`/livox/lidar_pc2`). This keeps 2D `/scan` running continuously even when the Livox driver runs in `xfer_format=1`.
  * **`fastlio_mapping`** (`src/laserMapping.cpp`): Performs 3D LiDAR-Inertial odometry and mapping using `/livox/lidar` + `/livox/imu`.
    * **Publishes:** `/cloud_registered`, `/cloud_registered_body`, `/cloud_effected`, `/Laser_map`, `/Odometry`, `/path`, and `odom → base_footprint` TF.
    * **Service:** `/map_save` (`std_srvs/srv/Trigger`) writes the accumulated 3D `.pcd` map to disk.

### 3.5 `amr_localization`
* **Launches & Config:** `launch/gps.launch.py`, `launch/localization.launch.py`, `config/dual_ekf_navsat.yaml`, `config/gps_driver.yaml`
* **Nodes:**
  * `nmea_serial_driver` (`gps.launch.py`): Reads `/dev/gps` (`9600` baud, `gps_link`) and publishes `/fix` and `/gps/vel`.
  * `ekf_filter_node_odom` (`robot_localization`): Fuses `/odom` (`vx`) and `/witmotion/imu` (`yaw`, `vyaw`) → `odometry/local` + `odom → base_footprint` TF.
  * `ekf_filter_node_map` (`robot_localization`): Fuses local sensors + `/odometry/gps` → `odometry/global` + `map → odom` TF.
  * `navsat_transform`: Converts `/fix` + `/witmotion/imu` + `odometry/global` → `/odometry/gps`.

### 3.6 `amr_navigation`
* **Launches & Config:** `launch/navigation.launch.py`, `launch/laserscan_converter.launch.py`, `config/nav2_params.yaml`, `behavior_trees/navigate_to_pose_smooth.xml`
* **Components:**
  * `pointcloud_to_laserscan`: Converts `/livox/lidar_pc2` (height window `0.15 m`–`0.85 m`, min range `0.28 m`, max range `20.0 m`) into 10 Hz 2D `LaserScan` on `/scan`.
  * **Nav2 Core Stack:** Included via `nav2_bringup/launch/navigation_launch.py` using `nav2_params.yaml` (AMCL likelihood-field config, `bt_navigator`, planners, controllers, local/global costmaps) and `navigate_to_pose_smooth.xml`.
  * **`waypoint_navigator`** (`amr_navigation/waypoint_navigator.py`): CLI mission runner using `nav2_simple_commander.BasicNavigator` for sequential waypoints with dwell time and looping.

### 3.7 `amr_bringup`
* **Launchers:**
  * `robot_base.launch.py`: Starts URDF (`robot_state_publisher`), `amr_hardware` (auto-disabling wheel-odom TF if EKF or FAST-LIO2 is active), `witmotion_ros2`, `livox_ros_driver2` + `livox_to_pc2_node` + `pointcloud_to_laserscan`, `realsense2_camera` (RGB `640x480@15`), and optionally GPS, FAST-LIO2, Dual-EKF, and RViz.
  * `mapping.launch.py`: Starts 3D mapping (`fastlio_mapping` + optional `octomap_server`, default) or 2D mapping (`slam_toolbox` `async_slam_toolbox_node`).
  * `map.launch.py`: Resolves map paths via `amr_bringup/map_utils.py`, launches Nav2 `localization_launch.py` (`map_server` + `amcl`), launches `scripts/pcd_map_server.py` (publishes latched `.pcd` on `/Laser_map`), and optionally `octomap_server`.
  * `navigation.launch.py`: Starts Nav2 stack (`load_map:=false` to pair with `map.launch.py`, or `load_map:=true` for combined `bringup_launch.py` + `pcd_map_server`).
  * `amr_system.launch.py`: Full combined robot bringup.
* **Map Export Pipeline (`scripts/save_map.sh`):**
  1. Calls FAST-LIO2 `/map_save` → `.pcd`
  2. Runs `scripts/pcd_to_ply.py` → `.ply`
  3. Runs `map_saver_cli` (if `/map` is active) or `scripts/pcd_to_2d_map.py` (projects 3D `.pcd` floor plan) → 2D `.yaml` + `.pgm`
  4. Saves `<map_name>.pose.json`.

### 3.8 `amr_web_gui`
* **Entry point:** `amr_web_gui/server.py` (`web_gui_node`, default port `5000`)
* **Core modules:**
  * `server.py`: Flask HTTP/REST API, authentication (`config/auth.json`), map library endpoints, and MJPEG video feed (`/camera/camera/color/image_raw`).
  * `process_manager.py` (`ProcessManager`): Spawns, monitors, and streams logs from `robot_base`, `mapping`, `navigation`, and `map_saver` ROS 2 launch processes.
  * `ros_bridge.py` (`RosBridge`, node `amr_web_gui_node`):
    * **Publishes:** `/cmd_vel`, `/cmd_vel_smoothed`, `/gui/estop`, `/initialpose`, `/goal_pose`.
    * **Actions & Services:** `NavigateToPose` client (`navigate_to_pose`) for single goals and multi-waypoint missions; `/reinitialize_global_localization`.
    * **Subscribes:** `/odom`, `/amcl_pose`, `/map`, `/plan`, `/scan`, `/camera/camera/color/image_raw`, `/fix`, `/teensy/status`, `/rosout`, `/global_costmap/costmap`, `/local_costmap/costmap`, `/cloud_registered`, `/Laser_map`, `/livox/lidar_pc2`, `/Odometry`, and TF tree.
  * `network_utils.py`: Wi-Fi scanning/connection and onboard hotspot control.

---

## 4. Common Runtime Flows

1. **Base Bringup:**
   `robot_base.launch.py` → starts `robot_state_publisher` + `arduino_serial_bridge` + `wheel_odometry_node` + `witmotion_node` + `livox_lidar_publisher` + `livox_to_pointcloud2` + `pointcloud_to_laserscan` + `realsense2_camera_node`.
2. **3D Mapping & Saving:**
   `robot_base.launch.py xfer_format:=1` + `mapping.launch.py` → `fastlio_mapping` builds `/Laser_map` and publishes `odom → base_footprint` (while `wheel_odometry_node` yields TF) → `save_map.sh <name>` exports `.pcd`, `.ply`, `.yaml`, `.pgm`, and `.pose.json` into `maps/`.
3. **Autonomous Navigation:**
   `robot_base.launch.py` + `map.launch.py map:=<name>` (`map_server` + `amcl` + `pcd_map_server`) + `navigation.launch.py` (Nav2 planner/controller/BT) → Nav2 reads `/scan`, `/odom`, `/map`, and TF (`map → odom → base_footprint`) and sends `/cmd_vel` → `arduino_serial_bridge` drives the 4 stepper wheels.
4. **Web GUI Control:**
   `amr-web-gui.service` (or `start_web_gui.sh`) launches `amr_web_gui`, which manages the above launches via `ProcessManager` and exchanges live telemetry, maps, camera frames, E-stop, teleop, and waypoint missions via `RosBridge`.
