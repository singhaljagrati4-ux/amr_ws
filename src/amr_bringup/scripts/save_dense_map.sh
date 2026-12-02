#!/usr/bin/env bash
# Script to save the Dense 3D Point Cloud Map from FAST-LIO, convert to .ply, and reload.

MAP_DIR="$HOME/amr_ws/maps"
mkdir -p "$MAP_DIR"

PCD_FILE="$MAP_DIR/my_pointcloud_map.pcd"
PLY_FILE="$MAP_DIR/my_pointcloud_map.ply"

echo "=================================================="
echo "Saving Dense 3D Point Cloud Map from FAST-LIO..."
echo "Target PCD: $PCD_FILE"
echo "=================================================="

# 1. Trigger FAST-LIO map save service
ros2 service call /map_save std_srvs/srv/Trigger {}

sleep 1

if [ -f "$PCD_FILE" ]; then
    echo "✅ PCD Map saved successfully: $PCD_FILE"
    
    # 2. Convert to PLY format for MeshLab / CloudCompare / Blender
    echo "Converting PCD to PLY..."
    python3 "$HOME/amr_ws/src/amr_bringup/scripts/pcd_to_ply.py" "$PCD_FILE" "$PLY_FILE"
    
    # 3. Automatically project 3D PCD into 2D Nav2 Map (.yaml + .pgm)
    echo "Generating 2D Nav2 Occupancy Map..."
    python3 "$HOME/amr_ws/src/amr_bringup/scripts/pcd_to_2d_map.py" "$PCD_FILE" "$MAP_DIR/my_map.yaml"
    ln -sf "$MAP_DIR/my_map.yaml" "$MAP_DIR/my_projected_map.yaml"
    ln -sf "$MAP_DIR/my_map.pgm" "$MAP_DIR/my_projected_map.pgm"

    # 4. Reload PCD map server if running (non-blocking)
    if ros2 service list 2>/dev/null | grep -q "/pcd_map_server/reload_map"; then
        ros2 service call /pcd_map_server/reload_map std_srvs/srv/Trigger {} 2>/dev/null || true
    fi
    echo "✅ All maps (3D PCD, 3D PLY, 2D YAML/PGM) saved successfully!"
else
    echo "⚠️ Warning: PCD file not found at $PCD_FILE. Ensure FAST-LIO is running!"
fi
