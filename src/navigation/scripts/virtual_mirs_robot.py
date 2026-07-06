#!/usr/bin/env python3

import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster


def yaw_to_quaternion(yaw):
    half_yaw = yaw * 0.5
    return (0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw))


def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class VirtualMirsRobot(Node):
    def __init__(self):
        super().__init__('virtual_mirs_robot')

        self.declare_parameter('initial_x', 0.5)
        self.declare_parameter('initial_y', 0.5)
        self.declare_parameter('initial_yaw', 0.0)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('laser_frame', 'laser')
        self.declare_parameter('cmd_vel_topic', 'cmd_vel')
        self.declare_parameter('odom_topic', 'odom')
        self.declare_parameter('scan_topic', 'scan')
        self.declare_parameter('publish_rate', 30.0)
        self.declare_parameter('scan_rate', 10.0)
        self.declare_parameter('max_linear_velocity', 0.45)
        self.declare_parameter('max_angular_velocity', 1.3)
        self.declare_parameter('cmd_vel_timeout_sec', 0.5)
        self.declare_parameter('publish_initial_pose', True)
        self.declare_parameter('initial_pose_count', 5)

        self.x = float(self.get_parameter('initial_x').value)
        self.y = float(self.get_parameter('initial_y').value)
        self.yaw = float(self.get_parameter('initial_yaw').value)
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.laser_frame = self.get_parameter('laser_frame').value
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        odom_topic = self.get_parameter('odom_topic').value
        scan_topic = self.get_parameter('scan_topic').value
        publish_rate = float(self.get_parameter('publish_rate').value)
        scan_rate = float(self.get_parameter('scan_rate').value)
        self.max_linear_velocity = float(
            self.get_parameter('max_linear_velocity').value
        )
        self.max_angular_velocity = float(
            self.get_parameter('max_angular_velocity').value
        )
        self.cmd_vel_timeout_sec = float(
            self.get_parameter('cmd_vel_timeout_sec').value
        )
        self.publish_initial_pose = bool(
            self.get_parameter('publish_initial_pose').value
        )
        self.initial_pose_remaining = int(
            self.get_parameter('initial_pose_count').value
        )

        self.linear_velocity = 0.0
        self.angular_velocity = 0.0
        self.last_cmd_time = self.get_clock().now()
        self.last_update_time = self.get_clock().now()

        self.tf_broadcaster = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, odom_topic, 10)
        self.scan_pub = self.create_publisher(LaserScan, scan_topic, 10)
        self.initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped,
            'initialpose',
            10,
        )
        self.cmd_sub = self.create_subscription(
            Twist,
            cmd_vel_topic,
            self.cmd_vel_callback,
            10,
        )

        self.create_timer(1.0 / publish_rate, self.update_robot)
        self.create_timer(1.0 / scan_rate, self.publish_scan)
        self.create_timer(0.5, self.publish_initial_pose_once)

        self.get_logger().info(
            'virtual robot ready: start=(%.2f, %.2f, %.2f), cmd=%s'
            % (self.x, self.y, self.yaw, cmd_vel_topic)
        )

    def cmd_vel_callback(self, msg):
        self.linear_velocity = self._clamp(
            msg.linear.x,
            -self.max_linear_velocity,
            self.max_linear_velocity,
        )
        self.angular_velocity = self._clamp(
            msg.angular.z,
            -self.max_angular_velocity,
            self.max_angular_velocity,
        )
        self.last_cmd_time = self.get_clock().now()

    def update_robot(self):
        now = self.get_clock().now()
        dt = (now - self.last_update_time).nanoseconds * 1.0e-9
        self.last_update_time = now

        cmd_age = (now - self.last_cmd_time).nanoseconds * 1.0e-9
        if cmd_age > self.cmd_vel_timeout_sec:
            linear_velocity = 0.0
            angular_velocity = 0.0
        else:
            linear_velocity = self.linear_velocity
            angular_velocity = self.angular_velocity

        self.x += linear_velocity * math.cos(self.yaw) * dt
        self.y += linear_velocity * math.sin(self.yaw) * dt
        self.yaw = normalize_angle(self.yaw + angular_velocity * dt)

        self.publish_odom(now, linear_velocity, angular_velocity)

    def publish_odom(self, now, linear_velocity, angular_velocity):
        qx, qy, qz, qw = yaw_to_quaternion(self.yaw)

        transform = TransformStamped()
        transform.header.stamp = now.to_msg()
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.translation.z = 0.0
        transform.transform.rotation.x = qx
        transform.transform.rotation.y = qy
        transform.transform.rotation.z = qz
        transform.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(transform)

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = linear_velocity
        odom.twist.twist.angular.z = angular_velocity
        odom.pose.covariance[0] = 0.01
        odom.pose.covariance[7] = 0.01
        odom.pose.covariance[35] = 0.02
        self.odom_pub.publish(odom)

    def publish_scan(self):
        now = self.get_clock().now()
        scan = LaserScan()
        scan.header.stamp = now.to_msg()
        scan.header.frame_id = self.laser_frame
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = math.radians(1.0)
        scan.time_increment = 0.0
        scan.scan_time = 0.1
        scan.range_min = 0.05
        scan.range_max = 4.0
        count = int(round((scan.angle_max - scan.angle_min) / scan.angle_increment)) + 1
        scan.ranges = [scan.range_max] * count
        self.scan_pub.publish(scan)

    def publish_initial_pose_once(self):
        if not self.publish_initial_pose or self.initial_pose_remaining <= 0:
            return

        self.initial_pose_remaining -= 1
        qx, qy, qz, qw = yaw_to_quaternion(self.yaw)

        initial_pose = PoseWithCovarianceStamped()
        initial_pose.header.stamp = self.get_clock().now().to_msg()
        initial_pose.header.frame_id = 'map'
        initial_pose.pose.pose.position.x = self.x
        initial_pose.pose.pose.position.y = self.y
        initial_pose.pose.pose.position.z = 0.0
        initial_pose.pose.pose.orientation.x = qx
        initial_pose.pose.pose.orientation.y = qy
        initial_pose.pose.pose.orientation.z = qz
        initial_pose.pose.pose.orientation.w = qw
        initial_pose.pose.covariance[0] = 0.25
        initial_pose.pose.covariance[7] = 0.25
        initial_pose.pose.covariance[35] = 0.0685
        self.initial_pose_pub.publish(initial_pose)

    def _clamp(self, value, minimum, maximum):
        return min(maximum, max(minimum, value))


def main(args=None):
    rclpy.init(args=args)
    node = VirtualMirsRobot()

    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
