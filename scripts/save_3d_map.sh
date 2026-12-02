#!/usr/bin/env bash
# ==============================================================================
# Helper Script: Save FAST-LIO 3D Point Cloud Map
# ==============================================================================

set -e

# Source ROS 2 environment
source /opt/ros/jazzy/setup.bash
[ -f /home/gyrotronics/ws_livox/install/setup.bash ] && source /home/gyrotronics/ws_livox/install/setup.bash
[ -f /home/gyrotronics/amr_ws/install/setup.bash ] && source /home/gyrotronics/amr_ws/install/setup.bash

echo "==> Requesting FAST-LIO to save 3D Point Cloud Map to PCD..."

if ros2 service list | grep -q "/map_save"; then
    ros2 service call /map_save std_srvs/srv/Trigger "{}"
    echo "==> 3D Map saved successfully to ~/amr_ws/maps/my_pointcloud_map.pcd"
else
    echo "[ERROR] /map_save service not found. Is 'ros2 launch amr_bringup mapping.launch.py' running?"
    exit 1
fi
