"""Shared helpers for resolving 2D map YAML and 3D PCD paths in launch files."""
import glob
import os
import sys
from launch_ros.actions import Node

DEFAULT_MAPS_DIR = '/home/gyrotronics/amr_ws/maps'


def _is_true(value: str) -> bool:
    return str(value).strip().lower() in ('true', '1', 'yes')


def create_pcd_map_server_node(pkg_bringup: str, resolved_pcd: str) -> Node:
    """Create the pcd_map_server Node publishing the 3D point cloud map to /Laser_map."""
    pcd_map_server_script = os.path.join(pkg_bringup, 'scripts', 'pcd_map_server.py')
    return Node(
        executable=sys.executable,
        arguments=[pcd_map_server_script],
        name='pcd_map_server',
        output='screen',
        parameters=[{
            'pcd_file': resolved_pcd,
            'frame_id': 'map',
            'publish_rate': 0.5,
        }]
    )


def create_octomap_node(pkg_bringup: str, octomap_file, use_sim_time) -> Node:
    """Create the optional octomap_server Node."""
    octomap_params = os.path.join(pkg_bringup, 'config', 'octomap_params.yaml')
    return Node(
        package='octomap_server',
        executable='octomap_server_node',
        name='octomap_server',
        output='screen',
        parameters=[
            octomap_params,
            {
                'octomap_path': octomap_file,
                'frame_id': 'map',
                'base_frame_id': 'base_footprint',
                'use_sim_time': use_sim_time
            }
        ],
        remappings=[
            ('cloud_in', '/cloud_registered')
        ]
    )


def _latest_map_yaml(maps_dir: str) -> str:
    """Return my_map.yaml if present, else the most recently modified .yaml in maps_dir."""
    preferred = os.path.join(maps_dir, 'my_map.yaml')
    if os.path.isfile(preferred):
        return preferred

    candidates = [
        p for p in glob.glob(os.path.join(maps_dir, '*.yaml'))
        if os.path.isfile(p)
    ]
    if candidates:
        return max(candidates, key=os.path.getmtime)
    return preferred


def resolve_map_yaml(raw_map: str, maps_dir: str = DEFAULT_MAPS_DIR) -> str:
    """Resolve full path, relative path, or short map name (e.g. 'map_3') to a .yaml file."""
    cleaned = os.path.expanduser((raw_map or '').strip())
    if not cleaned or cleaned.lower() == 'auto':
        return _latest_map_yaml(maps_dir)

    if os.path.isfile(cleaned):
        return os.path.abspath(cleaned)

    stem, ext = os.path.splitext(cleaned)
    candidates = [cleaned] if ext else [f'{cleaned}.yaml', cleaned]
    if not os.path.isabs(cleaned):
        candidates.extend(os.path.join(maps_dir, c) for c in (list(candidates)))

    for candidate in candidates:
        if os.path.isfile(candidate):
            return os.path.abspath(candidate)

    # Preserve non-existing target path clearly for Nav2 map_server diagnostics
    if not os.path.isabs(cleaned):
        return os.path.join(maps_dir, f'{cleaned}.yaml' if not ext else cleaned)
    return cleaned


def resolve_pcd_file(raw_pcd: str, resolved_map_yaml: str, maps_dir: str = DEFAULT_MAPS_DIR) -> str:
    """Resolve an explicit PCD argument or derive <map_stem>.pcd from resolved_map_yaml."""
    cleaned = os.path.expanduser((raw_pcd or '').strip())
    if not cleaned or cleaned.lower() == 'auto':
        map_stem, _ = os.path.splitext(resolved_map_yaml)
        derived_pcd = f'{map_stem}.pcd'
        if os.path.isfile(derived_pcd):
            return derived_pcd
        fallback = os.path.join(maps_dir, 'my_pointcloud_map.pcd')
        return fallback if os.path.isfile(fallback) else derived_pcd

    if os.path.isfile(cleaned):
        return os.path.abspath(cleaned)

    _, ext = os.path.splitext(cleaned)
    if not os.path.isabs(cleaned):
        for candidate in ([cleaned] if ext else [f'{cleaned}.pcd', cleaned]):
            in_maps = os.path.join(maps_dir, candidate)
            if os.path.isfile(in_maps):
                return os.path.abspath(in_maps)
        return os.path.join(maps_dir, f'{cleaned}.pcd' if not ext else cleaned)
    return cleaned
