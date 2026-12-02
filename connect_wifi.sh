#!/usr/bin/env bash
echo "=========================================================="
echo "📶 Connect AMR to a New Wi-Fi Network"
echo "=========================================================="

echo "Scanning for available Wi-Fi networks (forcing rescan)..."
nmcli dev wifi list --rescan yes || true

echo ""
read -p "Enter Wi-Fi Network Name (SSID): " WIFI_SSID
if [ -z "$WIFI_SSID" ]; then
    echo "❌ SSID cannot be empty. Exiting."
    exit 1
fi

read -s -p "Enter Wi-Fi Password: " WIFI_PASS
echo ""

echo ""
echo "Connecting to '$WIFI_SSID'..."
sudo nmcli dev wifi connect "$WIFI_SSID" password "$WIFI_PASS"

if [ $? -eq 0 ]; then
    NEW_IP=$(ip -4 addr show wlP1p1s0 2>/dev/null | grep -oP '(?<=inet\s)\d+(\.\d+){3}' | head -n1)
    echo ""
    echo "=========================================================="
    echo "✅ Successfully connected to '$WIFI_SSID'!"
    echo "   • New Robot IP: ${NEW_IP:-Check with: ip a}"
    echo "   • Web GUI:      http://${NEW_IP:-<ROBOT_IP>}:5000"
    echo "   • Hotspot has been automatically disabled."
    echo "=========================================================="
else
    echo "❌ Failed to connect to '$WIFI_SSID'. Please verify SSID and password."
fi
