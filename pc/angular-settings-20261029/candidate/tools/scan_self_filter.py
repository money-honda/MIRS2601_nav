"""/scan_raw -> /scan, preserving timestamps and finite non-robot obstacles."""
import copy
import json
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from self_filter_model import load_model


class ScanSelfFilter(Node):
    def __init__(self, config=None):
        super().__init__('scan_self_filter')
        self.model = load_model(config or Path(__file__).with_name('self_filter_config.json'))
        if self.model is None: raise ValueError('Do not launch self-filter with a disabled profile')
        self.output = self.create_publisher(LaserScan, '/scan', 10)
        self.status = self.create_publisher(String, '/scan_self_filter/status', 10)
        self.create_subscription(LaserScan, '/scan_raw', self.on_scan, qos_profile_sensor_data)
        self.at = 0.; self.published = 0; self.reason = 'waiting_raw_scan'
        self.counts = {}; self.indices = []; self.stamp = None
        self.create_timer(.2, self.publish_status)

    def on_scan(self, scan):
        try:
            if self.count_publishers('/scan_raw') != 1: raise ValueError('raw_scan_source_count')
            if scan.header.frame_id != self.model.frame_id: raise ValueError('laser_frame_mismatch')
            age = self.get_clock().now().nanoseconds*1e-9-(scan.header.stamp.sec+scan.header.stamp.nanosec*1e-9)
            if not -.1 <= age <= .5: raise ValueError('raw_scan_stale_or_clock_error')
            values, indices, counts = self.model.filter(scan.ranges, scan.angle_min, scan.angle_increment,
                                                        scan.range_min, scan.range_max)
            filtered = copy.deepcopy(scan); filtered.ranges = values
            self.output.publish(filtered)
            self.at = time.monotonic(); self.published += 1; self.reason = 'filtered'
            self.indices, self.counts = indices, counts
            self.stamp = [scan.header.stamp.sec, scan.header.stamp.nanosec]
        except (ValueError, TypeError) as error:
            # No pass-through on failure; downstream scan-age watchdogs stop.
            self.reason = str(error)

    def publish_status(self):
        status = String(); status.data = json.dumps({'reason': self.reason,
            'scan_age_s': time.monotonic()-self.at if self.at else None,
            'profile_sha256': self.model.digest, 'published': self.published,
            'masked_per_post': {p.name:self.counts.get(p.name,0) for p in self.model.posts},
            'masked_per_region': self.counts, 'masked_indices': self.indices,
            'stamp': self.stamp, 'input': '/scan_raw', 'output': '/scan'})
        self.status.publish(status)


def main():
    rclpy.init(); node = ScanSelfFilter()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__': main()
