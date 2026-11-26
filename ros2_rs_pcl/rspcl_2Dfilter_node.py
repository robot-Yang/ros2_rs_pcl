#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data

class LaserFilterNode(Node):

    def __init__(self):
        super().__init__('laser_filter')

        self.declare_parameter('box_x', [-0.3, 0.35])
        self.declare_parameter('box_y', [-0.85, 0.0])

        self.subscriber_ = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.publisher_ = self.create_publisher(LaserScan, '/LaserScan_filtered', 10)

    def scan_callback(self, scan_msg: LaserScan):
        box_x = self.get_parameter('box_x').get_parameter_value().double_array_value
        box_y = self.get_parameter('box_y').get_parameter_value().double_array_value

        if len(box_x) < 2 or len(box_y) < 2:
            self.get_logger().warn('Box parameters not set correctly, skipping filter')
            self.publisher_.publish(filtered_scan)
            return

        filtered_scan = LaserScan()
        filtered_scan.header = scan_msg.header
        filtered_scan.angle_min = scan_msg.angle_min
        filtered_scan.angle_max = scan_msg.angle_max
        filtered_scan.angle_increment = scan_msg.angle_increment
        filtered_scan.time_increment = scan_msg.time_increment
        filtered_scan.scan_time = scan_msg.scan_time
        filtered_scan.range_min = scan_msg.range_min
        filtered_scan.range_max = scan_msg.range_max
        filtered_scan.ranges = list(scan_msg.ranges)
        filtered_scan.intensities = list(scan_msg.intensities)

        for i, range_val in enumerate(scan_msg.ranges):

            # Skip already invalid readings
            if range_val < scan_msg.range_min or range_val > scan_msg.range_max:
                continue

            angle = scan_msg.angle_min + i * scan_msg.angle_increment

            # Convert polar → Cartesian
            x = range_val * math.cos(angle)
            y = range_val * math.sin(angle)

            # Invalidate points inside the exclusion box
            if x <= box_x[1] and x >= box_x[0] and y >= box_y[0] and y <= box_y[1]:
                filtered_scan.ranges[i] = float('inf')

        filtered_scan.header.stamp = self.get_clock().now().to_msg()
        self.publisher_.publish(filtered_scan)


def main(args=None):
    rclpy.init(args=args)
    node = LaserFilterNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
