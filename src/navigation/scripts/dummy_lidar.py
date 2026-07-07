#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class DummyLidar(Node):
    def __init__(self):
        super().__init__('dummy_lidar')

        self.declare_parameter('scan_topic', 'scan')
        self.declare_parameter('frame_id', 'laser')
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('angle_min', -math.pi)
        self.declare_parameter('angle_max', math.pi)
        self.declare_parameter('angle_increment_deg', 1.0)
        self.declare_parameter('range_min', 0.05)
        self.declare_parameter('range_max', 8.0)

        scan_topic = self.get_parameter('scan_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.angle_min = float(self.get_parameter('angle_min').value)
        self.angle_max = float(self.get_parameter('angle_max').value)
        self.angle_increment = math.radians(
            float(self.get_parameter('angle_increment_deg').value)
        )
        self.range_min = float(self.get_parameter('range_min').value)
        self.range_max = float(self.get_parameter('range_max').value)
        publish_rate = float(self.get_parameter('publish_rate').value)

        self.scan_count = (
            int(round((self.angle_max - self.angle_min) / self.angle_increment)) + 1
        )
        self.publisher = self.create_publisher(LaserScan, scan_topic, 10)
        self.timer = self.create_timer(1.0 / publish_rate, self.publish_scan)

        self.get_logger().info(
            'dummy lidar ready: topic=%s frame=%s beams=%d'
            % (scan_topic, self.frame_id, self.scan_count)
        )

    def publish_scan(self):
        now = self.get_clock().now()

        scan = LaserScan()
        scan.header.stamp = now.to_msg()
        scan.header.frame_id = self.frame_id
        scan.angle_min = self.angle_min
        scan.angle_max = self.angle_max
        scan.angle_increment = self.angle_increment
        scan.time_increment = 0.0
        scan.scan_time = self.timer.timer_period_ns * 1.0e-9
        scan.range_min = self.range_min
        scan.range_max = self.range_max
        scan.ranges = [self.range_max] * self.scan_count
        self.publisher.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = DummyLidar()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
