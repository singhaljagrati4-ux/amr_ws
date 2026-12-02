#!/usr/bin/env python3
"""
Convert FAST-LIO 3D .pcd point cloud directly into a 2D Nav2 Occupancy Grid (.yaml + .pgm).
"""
import os
import sys
import struct
import numpy as np
from PIL import Image
import scipy.ndimage as ndimage

def parse_pcd_points(pcd_path):
    if not os.path.exists(pcd_path):
        return []

    points = []
    fields = []
    sizes = []
    counts = []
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

def pcd_to_2d(pcd_path, out_yaml, resolution=0.05):
    if not os.path.exists(pcd_path):
        print(f"Error: PCD file not found: {pcd_path}")
        return False

    out_dir = os.path.dirname(out_yaml)
    base_name = os.path.splitext(os.path.basename(out_yaml))[0]
    out_pgm = os.path.join(out_dir, f"{base_name}.pgm")

    points = parse_pcd_points(pcd_path)

    pts = np.array(points)
    if len(pts) == 0:
        print("Error: No points in PCD.")
        return False

    # Filter extreme XY outlier reflections (e.g. stray rays through glass/doorways)
    if len(pts) > 100:
        x_lo, x_hi = np.percentile(pts[:, 0], 0.5), np.percentile(pts[:, 0], 99.5)
        y_lo, y_hi = np.percentile(pts[:, 1], 0.5), np.percentile(pts[:, 1], 99.5)
        inliers = (
            (pts[:, 0] >= x_lo - 1.5) & (pts[:, 0] <= x_hi + 1.5) &
            (pts[:, 1] >= y_lo - 1.5) & (pts[:, 1] <= y_hi + 1.5)
        )
        if np.sum(inliers) > 50:
            pts = pts[inliers]

    margin = 0.5
    x_min, x_max = pts[:, 0].min() - margin, pts[:, 0].max() + margin
    y_min, y_max = pts[:, 1].min() - margin, pts[:, 1].max() + margin

    width = int(np.ceil((x_max - x_min) / resolution))
    height = int(np.ceil((y_max - y_min) / resolution))

    grid = np.full((height, width), 205, dtype=np.uint8)

    floor_p5 = np.percentile(pts[:, 2], 5)
    floor_mask = (pts[:, 2] >= floor_p5 - 0.15) & (pts[:, 2] < floor_p5 + 0.18)
    floor_pts = pts[floor_mask]
    fx = np.floor((floor_pts[:, 0] - x_min) / resolution).astype(int)
    fy = np.floor((floor_pts[:, 1] - y_min) / resolution).astype(int)
    valid_f = (fx >= 0) & (fx < width) & (fy >= 0) & (fy < height)

    floor_grid = np.zeros((height, width), dtype=bool)
    floor_grid[fy[valid_f], fx[valid_f]] = True
    floor_grid = ndimage.binary_dilation(floor_grid, iterations=6)

    # Match pointcloud_to_laserscan height band (0.15m..0.85m) so doorways/ceilings
    # above robot height never block paths or mismatch 2D /scan in AMCL.
    obs_min_z = floor_p5 + 0.15
    obs_max_z = floor_p5 + 0.90
    obs_mask = (pts[:, 2] >= obs_min_z) & (pts[:, 2] <= obs_max_z)
    obs_pts = pts[obs_mask]
    ox = np.floor((obs_pts[:, 0] - x_min) / resolution).astype(int)
    oy = np.floor((obs_pts[:, 1] - y_min) / resolution).astype(int)
    valid_o = (ox >= 0) & (ox < width) & (oy >= 0) & (oy < height)

    obs_grid = np.zeros((height, width), dtype=bool)
    obs_grid[oy[valid_o], ox[valid_o]] = True

    # Bridge small gaps along walls so AMCL has solid wall contours
    close_size = 9 if len(pts) < 15000 else 3
    obs_grid = ndimage.binary_closing(obs_grid, structure=np.ones((close_size, close_size), dtype=bool))

    # Fill interior free-space pockets bounded by walls
    free_candidates = ndimage.binary_fill_holes(floor_grid | obs_grid)
    free_mask = free_candidates & (~obs_grid)
    grid[free_mask] = 254
    grid[obs_grid] = 0

    grid_ros = np.flipud(grid)
    im = Image.fromarray(grid_ros)
    im.save(out_pgm)

    with open(out_yaml, 'w') as f:
        f.write(f"""image: {os.path.basename(out_pgm)}
mode: trinary
resolution: {resolution:.3f}
origin: [{x_min:.3f}, {y_min:.3f}, 0.000]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
""")

    print(f"✅ Generated 2D Nav2 map: {out_yaml} & {out_pgm}")
    return True

if __name__ == '__main__':
    pcd_file = sys.argv[1] if len(sys.argv) > 1 else '/home/gyrotronics/amr_ws/maps/my_pointcloud_map.pcd'
    yaml_file = sys.argv[2] if len(sys.argv) > 2 else '/home/gyrotronics/amr_ws/maps/my_map.yaml'
    pcd_to_2d(pcd_file, yaml_file)
