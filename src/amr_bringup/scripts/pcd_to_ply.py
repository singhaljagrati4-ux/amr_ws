#!/usr/bin/env python3
"""
Utility script to convert FAST-LIO .pcd point cloud maps to .ply format.
Usage:
    python3 pcd_to_ply.py [input.pcd] [output.ply]
"""
import sys
import os
import numpy as np

def parse_pcd(pcd_path):
    if not os.path.exists(pcd_path):
        print(f"Error: File not found: {pcd_path}")
        return []

    points = []
    fields = []
    sizes = []
    counts = []
    points_count = 0
    data_mode = 'ascii'

    with open(pcd_path, 'rb') as f:
        while True:
            line = f.readline().decode('ascii', errors='ignore').strip()
            if not line or line.startswith('#'):
                continue
            parts = line.split()
            tag = parts[0].upper()
            if tag == 'FIELDS':
                fields = parts[1:]
            elif tag == 'SIZE':
                sizes = [int(x) for x in parts[1:]]
            elif tag == 'COUNT':
                counts = [int(x) for x in parts[1:]]
            elif tag == 'POINTS':
                points_count = int(parts[1])
            elif tag == 'DATA':
                data_mode = parts[1].lower()
                break

        if not counts:
            counts = [1] * len(fields)

        offsets = {}
        cur = 0
        for fld, sz, cnt in zip(fields, sizes, counts):
            offsets[fld] = cur
            cur += sz * cnt
        point_step = cur if cur > 0 else (32 if 'normal_x' in fields else 16)

        x_off = offsets.get('x', 0)
        y_off = offsets.get('y', 4)
        z_off = offsets.get('z', 8)

        if data_mode == 'binary':
            import struct
            raw = f.read()
            for off in range(0, len(raw) - point_step + 1, point_step):
                x = struct.unpack_from('f', raw, off + x_off)[0]
                y = struct.unpack_from('f', raw, off + y_off)[0]
                z = struct.unpack_from('f', raw, off + z_off)[0]
                if not (np.isnan(x) or np.isnan(y) or np.isnan(z)):
                    points.append((x, y, z))
        else:
            x_idx = fields.index('x') if 'x' in fields else 0
            y_idx = fields.index('y') if 'y' in fields else 1
            z_idx = fields.index('z') if 'z' in fields else 2
            for line in f:
                parts = line.decode('ascii', errors='ignore').split()
                if len(parts) > max(x_idx, y_idx, z_idx):
                    try:
                        x = float(parts[x_idx])
                        y = float(parts[y_idx])
                        z = float(parts[z_idx])
                        points.append((x, y, z))
                    except ValueError:
                        continue
    return points

def pcd_to_ply(pcd_path, ply_path):
    import numpy as np
    points = parse_pcd(pcd_path)
    if not points:
        print(f"Error: No points found in {pcd_path}")
        return False

    print(f"Read {len(points)} points from {pcd_path}")
    
    # Write PLY header and points
    with open(ply_path, 'w') as f:
        f.write("ply\n")
        f.write("format ascii 1.0\n")
        f.write(f"element vertex {len(points)}\n")
        f.write("property float x\n")
        f.write("property float y\n")
        f.write("property float z\n")
        f.write("end_header\n")
        for p in points:
            f.write(f"{p[0]:.4f} {p[1]:.4f} {p[2]:.4f}\n")

    print(f"Successfully saved PLY map to: {ply_path}")
    return True

if __name__ == '__main__':
    default_pcd = os.path.expanduser('~/amr_ws/maps/my_pointcloud_map.pcd')
    default_ply = os.path.expanduser('~/amr_ws/maps/my_pointcloud_map.ply')

    inp = sys.argv[1] if len(sys.argv) > 1 else default_pcd
    out = sys.argv[2] if len(sys.argv) > 2 else default_ply

    pcd_to_ply(inp, out)
