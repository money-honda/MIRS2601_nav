#!/usr/bin/env python3

import copy
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanSelfFilter(Node):
    def __init__(self):
        super().__init__('scan_self_filter')
        self.declare_parameter('input_topic', '/scan_raw')
        self.declare_parameter('output_topic', '/scan')
        self.declare_parameter('minimum_range', 0.30)
        self.declare_parameter(
            'blocked_sector_centers_deg',
            [-147.0, -27.0, 33.0, 147.0],
        )
        self.declare_parameter('blocked_sector_half_width_deg', 12.0)
        self.declare_parameter('blocked_sector_range', 0.45)

        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value
        self.minimum_range = float(self.get_parameter('minimum_range').value)
        self.blocked_sector_centers = [
            math.radians(value)
            for value in self.get_parameter('blocked_sector_centers_deg').value
        ]
        self.blocked_sector_half_width = math.radians(
            self.get_parameter('blocked_sector_half_width_deg').value
        )
        self.blocked_sector_range = float(
            self.get_parameter('blocked_sector_range').value
        )

        self.publisher = self.create_publisher(
            LaserScan,
            output_topic,
            10,
        )
        self.subscription = self.create_subscription(
            LaserScan,
            input_topic,
            self.scan_callback,
            qos_profile_sensor_data,
        )

    def scan_callback(self, msg):
        filtered = copy.deepcopy(msg)
        filtered.ranges = []
        for index, value in enumerate(msg.ranges):
            angle = msg.angle_min + index * msg.angle_increment
            in_blocked_sector = any(
                abs(math.atan2(math.sin(angle - center), math.cos(angle - center)))
                <= self.blocked_sector_half_width
                for center in self.blocked_sector_centers
            )
            remove = math.isfinite(value) and (
                value < self.minimum_range
                or (in_blocked_sector and value < self.blocked_sector_range)
            )
            filtered.ranges.append(float('inf') if remove else value)
        self.publisher.publish(filtered)


def main(args=None):
    rclpy.init(args=args)
    node = ScanSelfFilter()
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
