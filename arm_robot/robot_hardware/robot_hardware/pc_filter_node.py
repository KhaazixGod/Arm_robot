#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
import numpy as np

class PCFilterNode(Node):
    def __init__(self):
        super().__init__('pc_filter_node')
        
        self.sub = self.create_subscription(
            PointCloud2,
            '/camera/camera/depth/color/points',
            self.pc_callback,
            10
        )
        self.pub = self.create_publisher(PointCloud2, '/camera/filtered_points', 10)
        self.get_logger().info("PC Filter Node started. Clipping distance: 1.0m")

    def pc_callback(self, msg):
        # Đọc dữ liệu thô dưới dạng numpy array để tránh lỗi format
        # Chúng ta lấy x, y, z để lọc, các field khác giữ nguyên
        data_arr = pc2.read_points_numpy(msg, skip_nans=True)
        
        # RealSense thường trả về [x, y, z, rgb, ...]
        # Lọc theo cột thứ 3 (Z) < 1.0m
        mask = data_arr[:, 2] < 1.0
        filtered_points = data_arr[mask]

        if len(filtered_points) > 0:
            # Tạo cloud mới từ mảng đã lọc, dùng lại field của msg gốc
            filtered_msg = pc2.create_cloud(msg.header, msg.fields, filtered_points)
            self.pub.publish(filtered_msg)

def main(args=None):
    rclpy.init(args=args)
    node = PCFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()