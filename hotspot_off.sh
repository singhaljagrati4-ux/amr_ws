#!/usr/bin/env bash
echo "=========================================================="
echo "📶 Switching from Hotspot back to Regular Wi-Fi"
echo "=========================================================="

# Try to connect to primary saved Wi-Fi
sudo nmcli connection up "AirFiber-OXs4fr" 2>/dev/null || sudo nmcli connection up "smorphi" 2>/dev/null || {
    echo "⚠️  Could not auto-connect to known Wi-Fi. Available networks:"
    nmcli dev wifi list
}

echo ""
echo "✅ Switched back to client Wi-Fi mode."
echo "=========================================================="
