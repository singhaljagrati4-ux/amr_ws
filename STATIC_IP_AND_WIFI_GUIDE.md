# AMR Network & Web GUI Connection Guide

This guide explains how to:
1. **Set a Static IP** so your Web GUI URL never changes.
2. **Connect the Robot to a New Wi-Fi Network** when moving to a different router/location.
3. **Switch between Static IP and Dynamic DHCP**.

---

## 🌐 1. Quick Access Information

* **Web GUI Port:** `5000`
* **Current Access URL:** `http://<ROBOT_IP>:5000`
* **Direct on Robot Browser:** `http://localhost:5000`

To start the Web GUI:
```bash
cd ~/amr_ws
./start_web_gui.sh
```

---

## 📌 2. How to Set a Static IP for the Robot

When your robot uses DHCP (automatic IP), the router might give it a different IP address every time it boots or reconnects. Setting a **Static IP** ensures the robot's Web GUI URL always stays identical (e.g., `http://192.168.1.150:5000`).

### Method A: Using the Automated Script (Easiest)

Run the included configuration script:
```bash
cd ~/amr_ws
sudo bash scripts/set_static_ip.sh
```

Follow the prompts:
1. The script will show active network connections.
2. Enter your connection name (e.g., `AirFiber-OXs4fr` or your new Wi-Fi name).
3. Choose `1` for Static IP.
4. Enter your desired IP with subnet mask (e.g., `192.168.31.200/24`).
5. Enter your router's Gateway IP (e.g., `192.168.31.1`).
6. Press Enter for default DNS (`8.8.8.8,1.1.1.1`).

Done! You can now always open:
```
http://<YOUR_STATIC_IP>:5000
```

---

### Method B: Manual Configuration via Terminal (NetworkManager)

You can also set it directly with three commands:

```bash
# 1. View your active connection name
nmcli connection show --active

# 2. Assign the static IP, gateway, and DNS (Example: 192.168.31.200)
sudo nmcli connection modify "<CONNECTION_NAME>" \
    ipv4.addresses 192.168.31.200/24 \
    ipv4.gateway 192.168.31.1 \
    ipv4.dns "8.8.8.8,1.1.1.1" \
    ipv4.method manual

# 3. Apply the changes
sudo nmcli connection up "<CONNECTION_NAME>"
```

---

## 📶 3. How to Connect the Robot to a NEW Wi-Fi Network

When you take the robot to a new office, warehouse, or home, follow these steps:

### Step 1: Scan Available Wi-Fi Networks
In the robot terminal, run:
```bash
nmcli device wifi list
```
Locate your target Wi-Fi SSID (network name).

---

### Step 2: Connect to the New Wi-Fi
Connect with the network name and password:
```bash
sudo nmcli device wifi connect "<WIFI_NAME>" password "<WIFI_PASSWORD>"
```
*(Example: `sudo nmcli device wifi connect "Office_5G" password "SecretPass123"`)*

---

### Step 3: Find the Robot's New IP Address
Check what IP the new router assigned:
```bash
ip -brief address show wlP1p1s0
```
Or simply run:
```bash
hostname -I
```

You will see an IP like `192.168.1.45`.

---

### Step 4: Open the Web GUI on the New Network
1. Make sure your laptop/phone is connected to the **same new Wi-Fi**.
2. Start the GUI on the robot:
   ```bash
   cd ~/amr_ws
   ./start_web_gui.sh
   ```
3. In your laptop/phone browser, open:
   ```
   http://<NEW_ROBOT_IP>:5000
   ```
   *(e.g., `http://192.168.1.45:5000`)*

---

### Step 5: (Optional) Lock a Static IP on the New Network
Different routers use different IP subnets (e.g. `192.168.1.X`, `192.168.0.X`, or `10.0.0.X`).
To make the IP permanent on the new network:

1. Check the new gateway IP:
   ```bash
   ip route | grep default
   ```
   *(Example output: `default via 192.168.1.1 dev wlP1p1s0` -> Gateway is `192.168.1.1`)*

2. Run the script:
   ```bash
   cd ~/amr_ws
   sudo bash scripts/set_static_ip.sh
   ```
3. Type the new connection name, choose option `1`, and enter an IP within that router's range (e.g., `192.168.1.200/24` with gateway `192.168.1.1`).

---

## 🔄 4. How to Revert Back to Automatic DHCP (If needed)

If you ever want to switch back to automatic IP assignment:

### Using the script:
```bash
sudo bash scripts/set_static_ip.sh
```
Select option `2` (Revert to Dynamic DHCP).

### Or manually via terminal:
```bash
sudo nmcli connection modify "<CONNECTION_NAME>" ipv4.method auto
sudo nmcli connection modify "<CONNECTION_NAME>" ipv4.addresses ""
sudo nmcli connection modify "<CONNECTION_NAME>" ipv4.gateway ""
sudo nmcli connection up "<CONNECTION_NAME>"
```

---

## 🛠️ 5. Troubleshooting & Useful Commands

| Issue | Solution / Command |
| :--- | :--- |
| **Cannot open URL from laptop** | Ensure laptop and robot are on the **exact same Wi-Fi**. Ping the robot from your laptop: `ping <ROBOT_IP>` |
| **Check robot's active Wi-Fi** | `nmcli connection show --active` |
| **List saved connections** | `nmcli connection show` |
| **Forget / Delete an old Wi-Fi** | `sudo nmcli connection delete "<OLD_WIFI_NAME>"` |
| **Check if port 5000 is running** | `curl -I http://127.0.0.1:5000` |
