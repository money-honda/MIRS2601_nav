#!/usr/bin/env python3

import argparse
import time

import rclpy
from geometry_msgs.msg import Vector3, Vector3Stamped
from rclpy.node import Node


PHASE_COMMANDS = {
    'left-forward': (1, 0),
    'left-reverse': (-1, 0),
    'right-forward': (0, 1),
    'right-reverse': (0, -1),
    'both-forward': (1, 1),
    'both-reverse': (-1, -1),
}


class DriveOpenLoopTest(Node):
    def __init__(self, args):
        super().__init__('drive_open_loop_test')
        self.args = args
        self.ticks = None
        self.cps = None
        self.motor_output = None
        self.max_abs_left_cps = 0.0
        self.max_abs_right_cps = 0.0
        self.expected_output = None
        self.expected_output_seen = False

        self.motor_pwm_pub = self.create_publisher(Vector3, args.motor_pwm_topic, 10)
        self.create_subscription(
            Vector3Stamped, args.ticks_topic, self.ticks_callback, 10)
        self.create_subscription(
            Vector3Stamped, args.cps_topic, self.cps_callback, 10)
        self.create_subscription(
            Vector3, args.motor_output_topic, self.motor_output_callback, 10)

    def ticks_callback(self, msg):
        self.ticks = msg

    def cps_callback(self, msg):
        self.cps = msg
        self.max_abs_left_cps = max(self.max_abs_left_cps, abs(msg.vector.x))
        self.max_abs_right_cps = max(self.max_abs_right_cps, abs(msg.vector.y))

    def motor_output_callback(self, msg):
        self.motor_output = msg
        if self.expected_output is None:
            return

        actual = (int(round(msg.x)), int(round(msg.y)))
        watchdog_active = bool(round(msg.z))
        if actual == self.expected_output and watchdog_active:
            self.expected_output_seen = True

    def wait_for_diagnostic_topics(self):
        deadline = time.monotonic() + self.args.wait_timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.ticks is not None and self.cps is not None and self.motor_output is not None:
                return
        raise RuntimeError(
            'Timed out waiting for /wheel_ticks, /wheel_cps, and /motor_output')

    def publish_pwm(self, left_pwm, right_pwm):
        msg = Vector3()
        msg.x = float(left_pwm)
        msg.y = float(right_pwm)
        self.motor_pwm_pub.publish(msg)

    def hold_pwm(self, left_pwm, right_pwm, duration):
        period = 1.0 / self.args.command_rate
        deadline = time.monotonic() + duration
        while rclpy.ok() and time.monotonic() < deadline:
            started = time.monotonic()
            self.publish_pwm(left_pwm, right_pwm)
            cycle_deadline = started + period
            while rclpy.ok() and time.monotonic() < cycle_deadline:
                remaining = cycle_deadline - time.monotonic()
                rclpy.spin_once(self, timeout_sec=min(0.005, remaining))

    def stop(self, duration=None):
        if duration is None:
            duration = self.args.settle_time
        self.hold_pwm(0, 0, duration)

    def tick_snapshot(self):
        return int(round(self.ticks.vector.x)), int(round(self.ticks.vector.y))

    def run_phase(self, phase):
        left_scale, right_scale = PHASE_COMMANDS[phase]
        left_pwm = left_scale * self.args.pwm
        right_pwm = right_scale * self.args.pwm

        self.stop()
        start_left, start_right = self.tick_snapshot()
        self.max_abs_left_cps = 0.0
        self.max_abs_right_cps = 0.0
        self.expected_output = (left_pwm, right_pwm)
        self.expected_output_seen = False

        print('')
        print('phase=%s command=(%d, %d)' % (phase, left_pwm, right_pwm))
        self.hold_pwm(left_pwm, right_pwm, self.args.duration)

        expected_output_seen = self.expected_output_seen
        self.expected_output = None
        self.stop()
        end_left, end_right = self.tick_snapshot()

        print(
            'result phase=%s command_seen=%s '
            'delta_ticks=(%d, %d) peak_abs_cps=(%.1f, %.1f)'
            % (
                phase,
                expected_output_seen,
                end_left - start_left,
                end_right - start_right,
                self.max_abs_left_cps,
                self.max_abs_right_cps,
            )
        )

    def run(self):
        self.wait_for_diagnostic_topics()
        self.stop()
        for phase in self.args.phases:
            self.run_phase(phase)
        self.stop()


def parse_args():
    parser = argparse.ArgumentParser(
        description='Open-loop PWM and encoder test for micro_ros_drive_diagnostic')
    parser.add_argument('--pwm', type=int, default=120)
    parser.add_argument('--duration', type=float, default=1.5)
    parser.add_argument('--settle-time', type=float, default=0.8)
    parser.add_argument('--command-rate', type=float, default=20.0)
    parser.add_argument('--wait-timeout', type=float, default=8.0)
    parser.add_argument(
        '--phases',
        nargs='+',
        choices=tuple(PHASE_COMMANDS),
        default=['left-forward', 'right-forward'],
    )
    parser.add_argument('--motor-pwm-topic', default='/motor_pwm')
    parser.add_argument('--ticks-topic', default='/wheel_ticks')
    parser.add_argument('--cps-topic', default='/wheel_cps')
    parser.add_argument('--motor-output-topic', default='/motor_output')
    args = parser.parse_args()

    if not 1 <= args.pwm <= 220:
        parser.error('--pwm must be between 1 and 220')
    if args.duration <= 0.0 or args.settle_time <= 0.0:
        parser.error('--duration and --settle-time must be positive')
    if args.command_rate < 5.0:
        parser.error('--command-rate must be at least 5 Hz for the watchdog')
    return args


def main():
    args = parse_args()
    rclpy.init()
    node = DriveOpenLoopTest(args)
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop(duration=0.6)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
