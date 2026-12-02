#!/usr/bin/env python3
"""
High-performance ROS 2 node to convert livox_ros_driver2/msg/CustomMsg to sensor_msgs/msg/PointCloud2.
Ensures pointcloud_to_laserscan and Nav2 costmaps always receive /livox/lidar_pc2
regardless of whether FAST-LIO SLAM is active or stopped.
"""

import sys
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from livox_ros_driver2.msg import CustomMsg


class LivoxToPointCloud2Node(Node):
    def __init__(self):
        super().__init__('livox_to_pointcloud2')

        self.declare_parameter('input_topic', '/livox/lidar')
        self.declare_parameter('output_topic', '/livox/lidar_pc2')
        self.declare_parameter('target_frame', 'livox_frame')

        in_topic = self.get_parameter('input_topic').value
        out_topic = self.get_parameter('output_topic').value
        self.target_frame = self.get_parameter('target_frame').value

        # Standard PointCloud2 fields (x, y, z, intensity)
        self.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1)
        ]
        self.point_step = 16  # 4 * 4 bytes

        qos_sub = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        qos_pub = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.sub = self.create_subscription(
            CustomMsg,
            in_topic,
            self.custom_msg_callback,
            qos_sub
        )

        self.pub = self.create_publisher(
            PointCloud2,
            out_topic,
            qos_pub
        )

        self.get_logger().info(f"Livox CustomMsg -> PointCloud2 converter active: {in_topic} -> {out_topic} ({self.target_frame})")

    def custom_msg_callback(self, msg: CustomMsg):
        n_pts = msg.point_num
        if n_pts == 0 or len(msg.points) == 0:
            return

        # Fast extraction using numpy
        # CustomPoint fields: offset_time, x, y, z, reflectivity, tag, line
        pts_data = np.zeros(n_pts, dtype=[
            ('x', np.float32),
            ('y', np.float32),
            ('z', np.float32),
            ('intensity', np.float32)
        ])

        # In Python, list comprehension on ROS custom msg points
        for i, pt in enumerate(msg.points):
            pts_data[i] = (pt.x, pt.y, pt.z, float(pt.reflectivity))

        cloud_msg = PointCloud2()
        cloud_msg.header = msg.header
        if self.target_frame:
            cloud_msg.header.frame_id = self.target_frame
        cloud_msg.height = 1
        cloud_msg.width = n_pts
        cloud_msg.fields = self.fields
        cloud_msg.is_bigendian = False
        cloud_msg.point_step = self.point_step
        cloud_msg.row_step = self.point_step * n_pts
        cloud_msg.is_dense = False
        cloud_msg.data = pts_data.tobytes()

        self.pub.publish(cloud_msg)


def main(args=None):
    rclpy.init(args=args)
    node = LivoxToPointCloud2Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
