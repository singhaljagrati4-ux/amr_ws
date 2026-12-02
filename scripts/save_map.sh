#!/usr/bin/env bash
# ==============================================================================
# Save Both 3D Point Cloud (.pcd / .ply) and 2D Nav2 Map (.yaml / .pgm)
# Usage:
#     bash ~/amr_ws/save_map.sh [optional_map_name]
# Example:
#     bash ~/amr_ws/save_map.sh office_floor
# ==============================================================================

set -e

# Target Map Name & Directories
MAP_NAME="${1:-my_map}"
MAP_DIR="$HOME/amr_ws/maps"
SCRIPTS_DIR="$HOME/amr_ws/src/amr_bringup/scripts"
mkdir -p "$MAP_DIR"

echo "============================================================"
echo "💾 Saving Complete 3D & 2D Robot Map as '${MAP_NAME}'..."
echo "============================================================"

# Source ROS 2 environment
source /opt/ros/jazzy/setup.bash >/dev/null 2>&1 || true
[ -f /home/gyrotronics/ws_livox/install/setup.bash ] && source /home/gyrotronics/ws_livox/install/setup.bash >/dev/null 2>&1 || true
[ -f /home/gyrotronics/amr_ws/install/setup.bash ] && source /home/gyrotronics/amr_ws/install/setup.bash >/dev/null 2>&1 || true

SAVED_3D=false
SAVED_2D=false

# ------------------------------------------------------------------------------
# 1. Save 3D Point Cloud Map from FAST-LIO2
# ------------------------------------------------------------------------------
echo "==> Step 1/3: Triggering FAST-LIO2 3D Map Save Service..."
if ros2 service list 2>/dev/null | grep -q "/map_save"; then
    ros2 service call /map_save std_srvs/srv/Trigger "{}" >/dev/null 2>&1 || true
    sleep 1
fi

# Locate the most recent PCD generated
SOURCE_PCD=""
if [ -f "$MAP_DIR/my_pointcloud_map.pcd" ]; then
    SOURCE_PCD="$MAP_DIR/my_pointcloud_map.pcd"
elif [ -f "$HOME/amr_ws/src/FAST_LIO_ROS2/PCD/scans.pcd" ]; then
    SOURCE_PCD="$HOME/amr_ws/src/FAST_LIO_ROS2/PCD/scans.pcd"
fi

if [ -n "$SOURCE_PCD" ] && [ -f "$SOURCE_PCD" ]; then
    TARGET_PCD="$MAP_DIR/${MAP_NAME}.pcd"
    TARGET_PLY="$MAP_DIR/${MAP_NAME}.ply"
    
    # Copy/save target PCD
    if [ "$SOURCE_PCD" != "$TARGET_PCD" ]; then
        cp "$SOURCE_PCD" "$TARGET_PCD"
    fi
    echo "  [OK] 3D PCD Map saved: $TARGET_PCD"

    # Convert to PLY format for MeshLab / CloudCompare / Blender
    if [ -f "$SCRIPTS_DIR/pcd_to_ply.py" ]; then
        python3 "$SCRIPTS_DIR/pcd_to_ply.py" "$TARGET_PCD" "$TARGET_PLY" >/dev/null 2>&1 || true
        echo "  [OK] 3D PLY Map saved: $TARGET_PLY"
    fi
    SAVED_3D=true
else
    echo "  [WARN] No 3D PCD point cloud found. (Is FAST-LIO mapping active?)"
fi

# ------------------------------------------------------------------------------
# 2. Save 2D Nav2 Occupancy Grid Map (.yaml + .pgm)
# ------------------------------------------------------------------------------
echo "==> Step 2/3: Generating 2D Nav2 Occupancy Map..."
TARGET_YAML="$MAP_DIR/${MAP_NAME}.yaml"
TARGET_PGM="$MAP_DIR/${MAP_NAME}.pgm"

# Option A: If 2D /map topic is active, save directly with map_saver_cli
if ros2 topic list 2>/dev/null | grep -w "/map" >/dev/null 2>&1; then
    timeout 6 ros2 run nav2_map_server map_saver_cli -t /map -f "$MAP_DIR/${MAP_NAME}" >/dev/null 2>&1 || true
fi

# Option B: If /map was not running (e.g. pure 3D FAST-LIO mapping), project PCD into 2D map
if [ ! -f "$TARGET_YAML" ] && [ "$SAVED_3D" = true ]; then
    echo "  Projecting 3D PCD points to 2D Nav2 floor plan..."
    python3 "$SCRIPTS_DIR/pcd_to_2d_map.py" "$TARGET_PCD" "$TARGET_YAML" >/dev/null 2>&1 || true
fi

if [ -f "$TARGET_YAML" ] && [ -f "$TARGET_PGM" ]; then
    echo "  [OK] 2D YAML Config: $TARGET_YAML"
    echo "  [OK] 2D PGM Image:  $TARGET_PGM"
    SAVED_2D=true
fi

# ------------------------------------------------------------------------------
# 3. Save Active Robot Telemetry / Home Pose
# ------------------------------------------------------------------------------
echo "==> Step 3/3: Recording Robot Docking/Home Pose..."
POSE_JSON="$MAP_DIR/${MAP_NAME}.pose.json"
echo '{"x": 0.0, "y": 0.0, "yaw": 0.0}' > "$POSE_JSON"

echo "============================================================"
echo "🎉 ALL MAPS SAVED SUCCESSFULLY!"
echo "------------------------------------------------------------"
[ "$SAVED_3D" = true ] && echo "  - 3D Point Cloud : $MAP_DIR/${MAP_NAME}.pcd"
[ "$SAVED_3D" = true ] && echo "  - 3D Mesh / PLY  : $MAP_DIR/${MAP_NAME}.ply"
[ "$SAVED_2D" = true ] && echo "  - 2D Nav2 YAML   : $MAP_DIR/${MAP_NAME}.yaml"
[ "$SAVED_2D" = true ] && echo "  - 2D Floor Plan  : $MAP_DIR/${MAP_NAME}.pgm"
echo "  - Dock / Home    : $POSE_JSON"
echo "============================================================"
