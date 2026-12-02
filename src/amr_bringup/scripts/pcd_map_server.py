#!/usr/bin/env python3
"""
ROS 2 Point Cloud Map Server Node.
Loads dense 3D point cloud maps (.pcd) and publishes them on /Laser_map
with Transient Local (latched) QoS in the 'map' frame.
Also provides a service to reload the map on demand after saving with FAST-LIO.
"""

import os
import struct
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from std_srvs.srv import Trigger
import sensor_msgs_py.point_cloud2 as pc2


def read_pcd_file(pcd_path):
    """Parses binary or ASCII PCD file into a list of (x, y, z, intensity) tuples."""
    if not os.path.exists(pcd_path):
        return None

    points = []
    data_mode = 'ascii'
    point_fields = []
    point_step = 16

    with open(pcd_path, 'rb') as f:
        while True:
            raw_line = f.readline()
            if not raw_line:
                break
            line = raw_line.decode('ascii', errors='ignore').strip()
            if line.startswith('FIELDS'):
                point_fields = line.split()[1:]
            elif line.startswith('DATA'):
                data_mode = line.split()[1].lower()
                break

        if data_mode == 'binary':
            raw = f.read()
            # Fast-LIO typical format: x, y, z, normal_x, normal_y, normal_z, curvature, intensity
            # Or x, y, z, intensity (16 bytes)
            # Inspect length to determine step
            if len(raw) % 32 == 0 and len(raw) > 0:
                point_step = 32
                for offset in range(0, len(raw) - point_step + 1, point_step):
                    x, y, z = struct.unpack_from('fff', raw, offset)
                    # intensity is often at offset 28 in 32-byte PointXYZINormal
                    intensity = struct.unpack_from('f', raw, offset + 28)[0] if point_step >= 32 else 1.0
                    points.append((x, y, z, intensity))
            else:
                point_step = 16
                for offset in range(0, len(raw) - point_step + 1, point_step):
                    x, y, z, intensity = struct.unpack_from('ffff', raw, offset)
                    points.append((x, y, z, intensity))
        else:
            for raw_line in f:
                line = raw_line.decode('ascii', errors='ignore').strip()
                if not line:
                    continue
                parts = line.split()
                if len(parts) >= 3:
                    x = float(parts[0])
                    y = float(parts[1])
                    z = float(parts[2])
                    intensity = float(parts[3]) if len(parts) > 3 else 1.0
                    points.append((x, y, z, intensity))

    return points


class PCDMapServer(Node):
    def __init__(self):
        super().__init__('pcd_map_server')

        self.declare_parameter('pcd_file', '/home/gyrotronics/amr_ws/maps/my_pointcloud_map.pcd')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('publish_rate', 0.5)

        self.pcd_file = self.get_parameter('pcd_file').value
        self.frame_id = self.get_parameter('frame_id').value
        self.publish_rate = float(self.get_parameter('publish_rate').value)

        # Transient Local QoS to latch the 3D map for RViz and late joiners
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.cloud_pub = self.create_publisher(PointCloud2, '/Laser_map', qos)
        self.reload_srv = self.create_service(Trigger, '~/reload_map', self.reload_callback)

        self.cached_msg = None
        self.load_map()

        timer_period = 1.0 / max(self.publish_rate, 0.1)
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.get_logger().info(f"PCD Map Server ready. Loading from: {self.pcd_file}")

    def load_map(self):
        pcd_path = os.path.expanduser(self.pcd_file)
        if not os.path.exists(pcd_path):
            self.get_logger().warn(f"PCD map file not found: {pcd_path}. Waiting for it to be created...")
            self.cached_msg = None
            return False

        try:
            points = read_pcd_file(pcd_path)
            if not points:
                self.get_logger().warn(f"No points read from {pcd_path}.")
                return False

            header = Header()
            header.frame_id = self.frame_id
            header.stamp = self.get_clock().now().to_msg()

            fields = [
                PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
                PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
                PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
                PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
            ]

            self.cached_msg = pc2.create_cloud(header, fields, points)
            self.get_logger().info(f"Successfully loaded {len(points)} 3D points into PCD Map Server!")
            # Publish immediately
            self.cloud_pub.publish(self.cached_msg)
            return True
        except Exception as e:
            self.get_logger().error(f"Failed to load PCD file: {e}")
            return False

    def timer_callback(self):
        if self.cached_msg is not None:
            self.cached_msg.header.stamp = self.get_clock().now().to_msg()
            self.cloud_pub.publish(self.cached_msg)
        else:
            # Check if file has appeared in the background
            pcd_path = os.path.expanduser(self.pcd_file)
            if os.path.exists(pcd_path):
                self.load_map()

    def reload_callback(self, request, response):
        success = self.load_map()
        response.success = success
        response.message = "Map reloaded successfully" if success else "Failed to reload map"
        return response


def main(args=None):
    rclpy.init(args=args)
    node = PCDMapServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
