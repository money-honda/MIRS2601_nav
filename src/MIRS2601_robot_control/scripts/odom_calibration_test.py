#!/usr/bin/env python3

import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist, Vector3, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def angle_diff(end, start):
    diff = end - start
    while diff > math.pi:
        diff -= 2.0 * math.pi
    while diff < -math.pi:
        diff += 2.0 * math.pi
    return diff


class OdomCalibrationTest(Node):
    def __init__(self, args):
        super().__init__('odom_calibration_test')
        self.args = args
        self.odom = None
        self.ticks = None
        self.cmd_pub = self.create_publisher(Twist, args.cmd_vel_topic, 10)
        self.motor_pwm_pub = self.create_publisher(Vector3, args.motor_pwm_topic, 10)
        self.create_subscription(Odometry, args.odom_topic, self.odom_callback, 10)
        self.create_subscription(Vector3Stamped, args.ticks_topic, self.ticks_callback, 10)

    def odom_callback(self, msg):
        self.odom = msg

    def ticks_callback(self, msg):
        self.ticks = msg

    def wait_for_inputs(self):
        deadline = time.monotonic() + self.args.wait_timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.odom is not None and self.ticks is not None:
                return True
        return False

    def publish_cmd_for(self, linear, angular, duration):
        cmd = Twist()
        cmd.linear.x = linear
        cmd.angular.z = angular
        end_time = time.monotonic() + duration
        while rclpy.ok() and time.monotonic() < end_time:
            self.cmd_pub.publish(cmd)
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.05)
        self.stop()

    def stop(self):
        self.cmd_pub.publish(Twist())
        self.motor_pwm_pub.publish(Vector3())
        stop_until = time.monotonic() + self.args.settle_time
        while rclpy.ok() and time.monotonic() < stop_until:
            rclpy.spin_once(self, timeout_sec=0.05)

    def publish_raw_pwm_for(self, left_pwm, right_pwm, duration):
        msg = Vector3()
        msg.x = float(left_pwm)
        msg.y = float(right_pwm)
        end_time = time.monotonic() + duration
        while rclpy.ok() and time.monotonic() < end_time:
            self.motor_pwm_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.05)
        self.stop()

    def snapshot(self):
        odom = self.odom
        ticks = self.ticks
        return {
            'x': odom.pose.pose.position.x,
            'y': odom.pose.pose.position.y,
            'yaw': yaw_from_quaternion(odom.pose.pose.orientation),
            'left_ticks': int(round(ticks.vector.x)),
            'right_ticks': int(round(ticks.vector.y)),
        }

    def run(self):
        if not self.wait_for_inputs():
            raise RuntimeError('Timed out waiting for /odom and /wheel_ticks')

        start = self.snapshot()

        if self.args.raw_pwm is not None:
            duration = self.args.raw_duration
            left_pwm = self.args.raw_pwm
            right_pwm = self.args.raw_pwm
            expected = abs(self.args.distance)
            self.get_logger().info(
                'Starting raw PWM test: left=%d right=%d duration=%.2f s'
                % (left_pwm, right_pwm, duration)
            )
            self.publish_raw_pwm_for(left_pwm, right_pwm, duration)
        elif self.args.mode == 'straight':
            duration = abs(self.args.distance / self.args.linear_speed)
            linear = math.copysign(abs(self.args.linear_speed), self.args.distance)
            angular = 0.0
            expected = abs(self.args.distance)
            self.get_logger().info(
                'Starting %s test: linear=%.3f m/s angular=%.3f rad/s duration=%.2f s'
                % (self.args.mode, linear, angular, duration)
            )
            self.publish_cmd_for(linear, angular, duration)
        else:
            target_rad = math.radians(self.args.angle_deg)
            duration = abs(target_rad / self.args.angular_speed)
            linear = 0.0
            angular = math.copysign(abs(self.args.angular_speed), target_rad)
            expected = abs(target_rad)
            self.get_logger().info(
                'Starting %s test: linear=%.3f m/s angular=%.3f rad/s duration=%.2f s'
                % (self.args.mode, linear, angular, duration)
            )
            self.publish_cmd_for(linear, angular, duration)
        end = self.snapshot()

        dx = end['x'] - start['x']
        dy = end['y'] - start['y']
        distance = math.hypot(dx, dy)
        yaw_delta = angle_diff(end['yaw'], start['yaw'])
        left_delta = end['left_ticks'] - start['left_ticks']
        right_delta = end['right_ticks'] - start['right_ticks']

        print('')
        print('=== odom calibration result ===')
        print('mode: %s' % ('raw_pwm' if self.args.raw_pwm is not None else self.args.mode))
        print('start: x=%.4f y=%.4f yaw=%.3f ticks=(%d, %d)' % (
            start['x'], start['y'], start['yaw'], start['left_ticks'], start['right_ticks']))
        print('end:   x=%.4f y=%.4f yaw=%.3f ticks=(%d, %d)' % (
            end['x'], end['y'], end['yaw'], end['left_ticks'], end['right_ticks']))
        print('delta: distance=%.4f m yaw=%.3f rad left_ticks=%d right_ticks=%d' % (
            distance, yaw_delta, left_delta, right_delta))

        if self.args.mode == 'straight':
            if distance > 0.001:
                print('wheel radius scale hint: new_radius = current_radius * %.5f' % (
                    expected / distance))
            print('straightness hint: left/right tick ratio = %.5f' % (
                left_delta / right_delta if right_delta != 0 else float('inf')))
        else:
            measured = abs(yaw_delta)
            if measured > 0.001:
                print('wheel separation scale hint: new_separation = current_separation * %.5f' % (
                    measured / expected))


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', choices=['straight', 'turn'], default='straight')
    parser.add_argument('--distance', type=float, default=0.5)
    parser.add_argument('--angle-deg', type=float, default=90.0)
    parser.add_argument('--linear-speed', type=float, default=0.15)
    parser.add_argument('--angular-speed', type=float, default=0.5)
    parser.add_argument('--settle-time', type=float, default=1.0)
    parser.add_argument('--wait-timeout', type=float, default=8.0)
    parser.add_argument('--raw-pwm', type=int)
    parser.add_argument('--raw-duration', type=float, default=1.0)
    parser.add_argument('--cmd-vel-topic', default='/cmd_vel')
    parser.add_argument('--motor-pwm-topic', default='/motor_pwm')
    parser.add_argument('--odom-topic', default='/odom')
    parser.add_argument('--ticks-topic', default='/wheel_ticks')
    return parser.parse_args()


def main():
    args = parse_args()
    rclpy.init()
    node = OdomCalibrationTest(args)
    try:
        node.run()
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
