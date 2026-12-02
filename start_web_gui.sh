#!/usr/bin/env bash
# ==============================================================================
# AMR Web GUI Launcher
# Launches the Python Flask Web GUI & Robot Mission Control Station
# ==============================================================================

set -e

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null 2>&1 && pwd )"
cd "$DIR"

echo "=========================================================="
echo "🤖 Starting AMR Mission Control Station (Python Flask GUI)"
echo "=========================================================="

# 1. Source ROS 2 Jazzy
if [ -f "/opt/ros/jazzy/setup.bash" ]; then
    source /opt/ros/jazzy/setup.bash
else
    echo "⚠️  ROS 2 Jazzy setup.bash not found at /opt/ros/jazzy/setup.bash"
fi

# 2. Source Livox workspace if present
if [ -f "/home/gyrotronics/ws_livox/install/setup.bash" ]; then
    source /home/gyrotronics/ws_livox/install/setup.bash
fi

# 3. Source current workspace
if [ -f "$DIR/install/setup.bash" ]; then
    source "$DIR/install/setup.bash"
fi

# Detect Primary IP address – wait up to 15s for wireless interface
ROBOT_IP=""
for i in {1..15}; do
    ROBOT_IP=$(ip -4 addr show wlP1p1s0 2>/dev/null | grep -oP '(?<=inet\s)\d+(\.\d+){3}' | head -n1)
    if [ -n "$ROBOT_IP" ]; then
        break
    fi
    echo "Waiting for Wi-Fi interface wlP1p1s0 to obtain an IP (${i}/15)..."
    sleep 1
done

if [ -z "$ROBOT_IP" ]; then
    ROBOT_IP=$(hostname -I | awk '{print $1}')
fi
PORT=5000

echo ""
echo "📡 Web GUI will be accessible at:"
echo "   👉 http://${ROBOT_IP:-localhost}:${PORT}"
echo "   👉 http://127.0.0.1:${PORT}"
echo ""
echo "Press Ctrl+C to terminate the Web GUI."
echo "----------------------------------------------------------"

# Launch Flask Server in continuous loop so restarts recover immediately
export PYTHONPATH="$DIR/src/amr_web_gui:$PYTHONPATH"
while true; do
    echo "Starting AMR Web GUI Server..."
    python3 "$DIR/src/amr_web_gui/amr_web_gui/server.py" --host 0.0.0.0 --port "$PORT" || true
    echo "Server stopped. Restarting in 2s..."
    sleep 2
done
