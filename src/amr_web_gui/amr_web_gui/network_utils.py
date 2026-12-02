import socket
import subprocess
import re
import os

def get_network_interfaces():
    """
    Returns a dictionary of network interfaces and their IPv4 addresses,
    state, and connection type.
    """
    interfaces = {}
    try:
        output = subprocess.check_output(['ip', '-j', '-brief', 'address'], text=True)
        import json
        data = json.loads(output)
        for item in data:
            ifname = item.get('ifname', '')
            state = item.get('operstate', 'UNKNOWN')
            addr_info = item.get('addr_info', [])
            # Filter IPv4 addresses (IPv6 contains ':')
            ipv4_list = [a['local'] for a in addr_info if ':' not in a.get('local', '')]
            interfaces[ifname] = {
                'name': ifname,
                'state': state,
                'ipv4': ipv4_list[0] if ipv4_list else None,
                'all_ipv4': ipv4_list
            }
    except Exception:
        # Fallback to standard ip -brief command without -j if json is unsupported
        try:
            output = subprocess.check_output(['ip', '-brief', 'address'], text=True)
            for line in output.strip().split('\n'):
                parts = line.split()
                if len(parts) >= 2:
                    ifname = parts[0]
                    state = parts[1]
                    ips = [p.split('/')[0] for p in parts[2:] if '.' in p]
                    interfaces[ifname] = {
                        'name': ifname,
                        'state': state,
                        'ipv4': ips[0] if ips else None,
                        'all_ipv4': ips
                    }
        except Exception:
            pass

    return interfaces

def get_primary_ip():
    """
    Attempts to determine the primary external IPv4 address of the robot.
    """
    # 1. Try connecting UDP socket to external IP to find local outbound address
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(0.5)
        s.connect(('8.8.8.8', 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        pass

    # 2. Check detected interfaces
    ifaces = get_network_interfaces()
    # Prioritize wireless or ethernet over loopback/docker/l4tbr
    preferred = ['wl', 'en', 'eth', 'mgbe']
    for prefix in preferred:
        for name, info in ifaces.items():
            if name.startswith(prefix) and info['ipv4'] and info['state'] == 'UP':
                return info['ipv4']

    for name, info in ifaces.items():
        if info['ipv4'] and not name.startswith(('lo', 'docker', 'l4tbr')):
            return info['ipv4']

    return '127.0.0.1'

def get_connection_details():
    """
    Queries nmcli for connection information, indicating whether DHCP or Static IP is active.
    """
    details = []
    try:
        output = subprocess.check_output(['nmcli', '-t', '-f', 'NAME,UUID,TYPE,DEVICE', 'connection', 'show', '--active'], text=True)
        for line in output.strip().split('\n'):
            if not line:
                continue
            parts = line.split(':')
            if len(parts) >= 4:
                conn_name, uuid, conn_type, device = parts[0], parts[1], parts[2], parts[3]
                
                # Check method
                method = 'unknown'
                ip_addr = 'unknown'
                try:
                    ip_out = subprocess.check_output(['nmcli', '-g', 'ipv4.method,ipv4.addresses', 'connection', 'show', uuid], text=True)
                    m_parts = ip_out.strip().split('\n')
                    if len(m_parts) >= 1:
                        method = 'Static' if m_parts[0] == 'manual' else 'DHCP (Dynamic)'
                    if len(m_parts) >= 2 and m_parts[1]:
                        ip_addr = m_parts[1]
                except Exception:
                    pass

                details.append({
                    'name': conn_name,
                    'device': device,
                    'type': conn_type,
                    'method': method,
                    'ip': ip_addr
                })
    except Exception:
        pass
    return details

def scan_wifi(rescan=False):
    """
    Scans for nearby Wi-Fi networks and returns deduplicated list sorted by signal strength.
    """
    cmd = ['nmcli', '-t', '-f', 'IN-USE,SSID,SIGNAL,SECURITY', 'dev', 'wifi', 'list']
    if rescan:
        cmd += ['--rescan', 'yes']
    try:
        output = subprocess.check_output(cmd, text=True, timeout=7)
        networks = {}
        for line in output.strip().split('\n'):
            if not line:
                continue
            parts = line.split(':')
            if len(parts) >= 4:
                in_use = (parts[0].strip() == '*')
                ssid = parts[1].strip()
                if not ssid:
                    continue
                try:
                    signal = int(parts[2].strip())
                except ValueError:
                    signal = 0
                security = parts[3].strip() or 'Open'

                # If ssid already seen, keep highest signal or in_use
                if ssid not in networks or in_use or signal > networks[ssid]['signal']:
                    networks[ssid] = {
                        'ssid': ssid,
                        'signal': signal,
                        'security': security,
                        'in_use': in_use
                    }
        # Sort by in_use first, then by signal descending
        result = list(networks.values())
        result.sort(key=lambda x: (not x['in_use'], -x['signal']))
        return result
    except Exception:
        return []

def get_wifi_status():
    """
    Returns current Wi-Fi status including SSID, mode, IP, and Hotspot state.
    """
    cur_hostname = socket.gethostname() or 'gyrotronix'
    status = {
        'connected': False,
        'ssid': None,
        'mode': 'disconnected',  # 'client', 'hotspot', 'disconnected'
        'ip': None,
        'hotspot_active': False,
        'mdns_url': f'http://{cur_hostname}.local:5000',
        'ip_url': None
    }
    try:
        output = subprocess.check_output(['nmcli', '-t', '-f', 'NAME,TYPE,DEVICE', 'connection', 'show', '--active'], text=True)
        for line in output.strip().split('\n'):
            parts = line.split(':')
            if len(parts) >= 3 and parts[1] == '802-11-wireless':
                name = parts[0]
                if 'Hotspot' in name or name == 'HULC-Hotspot':
                    status['hotspot_active'] = True
                    status['mode'] = 'hotspot'
                    status['ssid'] = 'HULC1.0-AMR'
                else:
                    status['connected'] = True
                    status['mode'] = 'client'
                    status['ssid'] = name
                break

        ip_out = subprocess.check_output(['ip', '-4', 'addr', 'show', 'wlP1p1s0'], text=True)
        m = re.search(r'inet\s+(\d+\.\d+\.\d+\.\d+)', ip_out)
        if m:
            status['ip'] = m.group(1)
            status['ip_url'] = f"http://{status['ip']}:5000"
            if not status['connected'] and not status['hotspot_active']:
                status['connected'] = True
    except Exception:
        pass

    return status

def connect_wifi(ssid, password=None):
    """
    Connects to a Wi-Fi network using nmcli.
    """
    if not ssid:
        return False, "SSID cannot be empty."
    cmd = ['nmcli', 'dev', 'wifi', 'connect', ssid]
    if password:
        cmd += ['password', password]
    try:
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=25)
        if res.returncode == 0:
            return True, f"Successfully connected to {ssid}"
        else:
            err = res.stderr.strip() or res.stdout.strip() or "Connection failed"
            return False, err
    except subprocess.TimeoutExpired:
        return False, "Connection request timed out. The robot might still be attempting to associate."
    except Exception as e:
        return False, str(e)

def toggle_hotspot(enable=True):
    """
    Switches between Hotspot mode and client Wi-Fi mode.
    """
    try:
        if enable:
            res = subprocess.run(['nmcli', 'connection', 'up', 'HULC-Hotspot'], capture_output=True, text=True, timeout=15)
            if res.returncode == 0:
                return True, "Hotspot 'HULC1.0-AMR' activated. Robot IP is 192.168.4.1"
            return False, res.stderr.strip() or "Failed to start hotspot"
        else:
            # Switch back to saved client Wi-Fi or bring down hotspot
            saved = get_saved_wifi_connections()
            client_conn = None
            for conn in saved:
                if not conn.get('is_protected') and conn.get('name'):
                    client_conn = conn['name']
                    break
            if client_conn:
                res = subprocess.run(['nmcli', 'connection', 'up', client_conn], capture_output=True, text=True, timeout=12)
                if res.returncode == 0:
                    return True, f"Connected back to '{client_conn}'."
            subprocess.run(['nmcli', 'connection', 'down', 'HULC-Hotspot'], capture_output=True, text=True, timeout=8)
            return True, "Hotspot stopped."
    except Exception as e:
        return False, str(e)

def get_saved_wifi_connections():
    """
    Returns a list of saved Wi-Fi connections, marking whether each is protected (hotspot).
    """
    saved = []
    try:
        output = subprocess.check_output(
            ['nmcli', '-t', '-f', 'NAME,UUID,TYPE,AUTOCONNECT', 'connection', 'show'],
            text=True
        )
        for line in output.strip().split('\n'):
            parts = line.split(':')
            if len(parts) >= 4 and parts[2] == '802-11-wireless':
                name = parts[0]
                uuid = parts[1]
                autoconnect = (parts[3].strip() == 'yes')
                
                # Check if it's the protected hotspot
                is_protected = (
                    name in ['HULC-Hotspot', 'HULC1.0-AMR'] or 
                    'hotspot' in name.lower()
                )
                
                # Extra check for mode=ap
                if not is_protected:
                    try:
                        mode_out = subprocess.check_output(
                            ['nmcli', '-g', '802-11-wireless.mode', 'connection', 'show', uuid],
                            text=True, timeout=2
                        ).strip()
                        if mode_out == 'ap':
                            is_protected = True
                    except Exception:
                        pass

                saved.append({
                    'name': name,
                    'uuid': uuid,
                    'autoconnect': autoconnect,
                    'is_protected': is_protected
                })
    except Exception:
        pass
    return saved

def forget_wifi_connection(name_or_uuid):
    """
    Deletes a saved Wi-Fi connection by name or UUID.
    Strictly prevents deleting HULC-Hotspot or any AP mode hotspot.
    """
    if not name_or_uuid:
        return False, "Connection identifier is required."

    target = name_or_uuid.strip()

    # 1. Protection rule: Name check
    if target in ['HULC-Hotspot', 'HULC1.0-AMR'] or 'hotspot' in target.lower():
        return False, "Action blocked: System Hotspot ('HULC-Hotspot') is protected and cannot be deleted."

    # 2. Protection rule: Query connection mode and id
    try:
        out = subprocess.check_output(
            ['nmcli', '-g', '802-11-wireless.mode,connection.id', 'connection', 'show', target],
            text=True, timeout=3
        ).strip().split('\n')
        if len(out) >= 1 and out[0] == 'ap':
            return False, "Action blocked: Hotspot / AP connections are protected and cannot be deleted."
        if len(out) >= 2 and ('hotspot' in out[1].lower() or out[1] == 'HULC-Hotspot'):
            return False, "Action blocked: System Hotspot is protected and cannot be deleted."
    except Exception:
        pass

    # 3. Perform deletion
    try:
        res = subprocess.run(['nmcli', 'connection', 'delete', target], capture_output=True, text=True, timeout=10)
        if res.returncode == 0:
            return True, f"Successfully removed '{target}' from saved networks."
        else:
            err = res.stderr.strip() or res.stdout.strip() or "Failed to delete connection"
            return False, err
    except Exception as e:
        return False, str(e)
