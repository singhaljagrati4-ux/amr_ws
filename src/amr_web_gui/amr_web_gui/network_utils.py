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
