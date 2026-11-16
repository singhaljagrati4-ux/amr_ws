#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
RULES_SRC="${WORKSPACE_DIR}/deploy/99-robot-sensors.rules"
RULES_DEST="/etc/udev/rules.d/99-robot-sensors.rules"

echo "[INFO] Installing udev rules from ${RULES_SRC} to ${RULES_DEST}..."
sudo cp "${RULES_SRC}" "${RULES_DEST}"

echo "[INFO] Reloading and triggering udev rules..."
sudo udevadm control --reload-rules
sudo udevadm trigger

echo "[INFO] Checking symlinks:"
ls -la /dev/gps /dev/imu /dev/arduino 2>/dev/null || true
echo "[INFO] Udev rules updated successfully!"
