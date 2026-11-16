#!/usr/bin/env bash
# ==============================================================================
# AMR Static IP Configuration Utility (NetworkManager nmcli)
# ==============================================================================

set -e

echo "=========================================================="
echo "🤖 AMR Static IP Configuration Helper"
echo "=========================================================="

if [ "$EUID" -ne 0 ]; then
  echo "⚠️  Please run this script with sudo privileges:"
  echo "    sudo bash $0"
  exit 1
fi

echo ""
echo "Active Network Connections:"
nmcli -t -f NAME,DEVICE,TYPE,STATE connection show --active

echo ""
read -p "Enter connection NAME from above to configure (e.g., 'AirFiber-OXs4fr' or 'Wired connection 1'): " CONN_NAME

if [ -z "$CONN_NAME" ]; then
  echo "❌ Connection name cannot be empty. Exiting."
  exit 1
fi

echo ""
echo "Configuration options for connection '$CONN_NAME':"
echo "  1) Set Static IPv4 Address"
echo "  2) Revert to Dynamic DHCP"
read -p "Select option (1 or 2): " CHOICE

if [ "$CHOICE" == "1" ]; then
  read -p "Enter Static IPv4 with subnet mask (e.g. 192.168.31.200/24): " STATIC_IP
  read -p "Enter Gateway IP (e.g. 192.168.31.1): " GATEWAY_IP
  read -p "Enter DNS Servers (default: 8.8.8.8,1.1.1.1): " DNS_IPS
  DNS_IPS=${DNS_IPS:-"8.8.8.8,1.1.1.1"}

  echo ""
  echo "Applying Static IP configuration:"
  echo "  - Connection: $CONN_NAME"
  echo "  - IP:         $STATIC_IP"
  echo "  - Gateway:    $GATEWAY_IP"
  echo "  - DNS:        $DNS_IPS"
  echo ""

  nmcli connection modify "$CONN_NAME" \
    ipv4.addresses "$STATIC_IP" \
    ipv4.gateway "$GATEWAY_IP" \
    ipv4.dns "$DNS_IPS" \
    ipv4.method manual

  echo "Restarting network connection to apply changes..."
  nmcli connection up "$CONN_NAME"

  echo "✅ Static IP successfully configured!"
  echo "   You can now access your robot at: http://${STATIC_IP%/*}:5000"

elif [ "$CHOICE" == "2" ]; then
  echo "Reverting '$CONN_NAME' to DHCP (automatic IP)..."
  nmcli connection modify "$CONN_NAME" ipv4.method auto
  nmcli connection modify "$CONN_NAME" ipv4.addresses ""
  nmcli connection modify "$CONN_NAME" ipv4.gateway ""
  nmcli connection up "$CONN_NAME"
  echo "✅ Connection reverted to DHCP."

else
  echo "Invalid option. Exiting."
  exit 1
fi
