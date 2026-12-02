#!/usr/bin/env bash
echo "=========================================================="
echo "📡 Activating Offline Hotspot: HULC1.0-AMR"
echo "=========================================================="

sudo nmcli connection up "HULC-Hotspot"

echo ""
echo "✅ Hotspot is now ACTIVE!"
echo "   • Wi-Fi SSID: HULC1.0-AMR"
echo "   • Password:   JaiBharat@123"
echo "   • Robot IP:   192.168.4.1"
echo "   • Web GUI:    http://192.168.4.1:5000"
echo "=========================================================="
