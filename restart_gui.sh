#!/usr/bin/env bash
set -e

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null 2>&1 && pwd )"
cd "$DIR"

echo "=========================================================="
echo "🔄 Rebuilding & Restarting AMR Web GUI"
echo "=========================================================="

# 1. Build the package
colcon build --packages-select amr_web_gui --symlink-install

# 2. Restart the background server process
PID=$(pgrep -f "amr_web_gui/server.py" | head -n1 || true)
if [ -n "$PID" ]; then
    echo "Restarting server process (PID: $PID)..."
    kill -2 "$PID" 2>/dev/null || true
    sleep 5
    echo "✅ AMR Web GUI refreshed successfully!"
else
    echo "ℹ️  Server not running as background service. You can start it with:"
    echo "   bash ~/amr_ws/start_web_gui.sh"
fi

echo "👉 Refresh your browser with Ctrl + Shift + R"
echo "=========================================================="
