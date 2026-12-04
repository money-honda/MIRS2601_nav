import json
import math
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

rclpy.init()
node = rclpy.create_node('lidar_resume_observer')
records = []
start = time.monotonic()
last_report = start

def observe(message):
    records.append({
        'elapsed': time.monotonic() - start,
        'stamp_ns': message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec,
        'frame': message.header.frame_id,
        'points': len(message.ranges),
        'valid_points': sum(math.isfinite(x) and message.range_min <= x <= message.range_max for x in message.ranges),
    })

subscription = node.create_subscription(LaserScan, '/scan', observe, qos_profile_sensor_data)
while time.monotonic() - start < 60:
    rclpy.spin_once(node, timeout_sec=0.2)
    now = time.monotonic()
    if now - last_report >= 10:
        print(json.dumps({'elapsed_s': round(now-start, 1), 'received': len(records), 'since_last_scan_s': round(now-start-records[-1]['elapsed'], 2) if records else None}), flush=True)
        last_report = now

gaps = [(b['stamp_ns']-a['stamp_ns'])/1e9 for a,b in zip(records, records[1:])]
arrivals = [b['elapsed']-a['elapsed'] for a,b in zip(records, records[1:])]
summary = {
    'received': len(records),
    'sensor_hz': (len(records)-1)/((records[-1]['stamp_ns']-records[0]['stamp_ns'])/1e9) if len(records)>1 and records[-1]['stamp_ns']>records[0]['stamp_ns'] else None,
    'max_stamp_gap_s': max(gaps, default=None),
    'max_arrival_gap_s': max(arrivals, default=None),
    'stamp_gaps_over_0_3s': sum(x>0.3 for x in gaps),
    'duplicates_or_backwards': sum(x<=0 for x in gaps),
    'frames': sorted(set(x['frame'] for x in records)),
    'point_counts': sorted(set(x['points'] for x in records)),
    'min_valid_points': min((x['valid_points'] for x in records), default=None),
    'seconds_since_last_scan': time.monotonic()-start-records[-1]['elapsed'] if records else None,
}
result = {'summary':summary, 'records':records}
path = '/home/mirs2601/mirs260x_migration/logs/lidar-resume-receive-20261011-' + time.strftime('%H%M%S') + '.json'
with open(path, 'w') as output:
    json.dump(result, output, indent=2)
print(json.dumps({'summary':summary, 'saved':path}), flush=True)
node.destroy_node()
rclpy.shutdown()
