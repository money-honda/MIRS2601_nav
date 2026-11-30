#!/usr/bin/env python3
"""Stationary synthetic sensors for isolated offline validation only."""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

class Fixture(Node):
    def __init__(self):
        super().__init__('offline_fixture')
        self.odom = self.create_publisher(Odometry, '/odom', 10)
        self.scan = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.timer = self.create_timer(0.1, self.publish)
    def publish(self):
        stamp = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.orientation.w = 1.0
        self.odom.publish(odom)
        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = 'laser'
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = 2 * math.pi / 359
        scan.range_min = 0.15
        scan.range_max = 20.0
        scan.scan_time = 0.1
        scan.ranges = [float('inf')] * 360
        self.scan.publish(scan)

def main():
    rclpy.init()
    node = Fixture()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
if __name__ == '__main__': main()
