"""Pi 4: read-only ROS2 diagnostics, without publishing or requesting motion."""
import argparse
import json
import math
import time


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--approach-topic', default='/gaze_test/status',
                        choices=('/gaze_test/status', '/camera_approach/status'))
    parser.add_argument('--seconds', type=float, default=10)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 1 <= args.seconds <= 120:
        parser.error('--secondsは1〜120')
    import rclpy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import String

    rclpy.init(args=[])
    node = rclpy.create_node('mirs_integration_readonly_probe')
    last = {}

    def note(name, payload):
        last[name] = (time.monotonic(), payload)

    def approach(msg):
        try:
            data = json.loads(msg.data)
            note('approach', {k: data.get(k) for k in ('state', 'motion_enabled', 'distance_m', 'stop_distance_m')})
        except (ValueError, AttributeError):
            pass

    def output(msg):
        note('safe_output', {'linear_x': msg.linear.x, 'angular_z': msg.angular.z})

    node.create_subscription(String, args.approach_topic, approach, 10)
    node.create_subscription(Twist, '/cmd_vel_safe', output, 10)
    try:
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        now = time.monotonic()
        evidence = {name: last[name][1] if name in last and now - last[name][0] < 0.5 else None
                    for name in ('approach', 'safe_output')}
        evidence['appendix'] = 'Read-only observation; does not certify physical clearance or lock motors.'
        print(json.dumps(evidence, ensure_ascii=False))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
