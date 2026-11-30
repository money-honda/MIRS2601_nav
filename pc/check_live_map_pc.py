import json, time
import rclpy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from tf2_ros import Buffer, TransformListener
rclpy.init()
node = rclpy.create_node('check_live_map_pc')
buffer = Buffer()
listener = TransformListener(buffer, node)
maps, scans = [], []
qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
subscriptions = [node.create_subscription(OccupancyGrid, '/map', maps.append, qos), node.create_subscription(LaserScan, '/scan', scans.append, qos_profile_sensor_data)]
start = time.monotonic()
while time.monotonic() - start < 20:
    rclpy.spin_once(node, timeout_sec=.05)
result = {'maps_received': len(maps), 'scans_received': len(scans), 'transforms': {}, 'map_subscribers': [x.node_name for x in node.get_subscriptions_info_by_topic('/map')]}
if maps:
    result['map'] = {'frame': maps[-1].header.frame_id, 'width': maps[-1].info.width, 'height': maps[-1].info.height}
for frame in ('base_link', 'laser'):
    try:
        t = buffer.lookup_transform('map', frame, rclpy.time.Time())
        result['transforms'][frame] = {'x': t.transform.translation.x, 'y': t.transform.translation.y}
    except Exception as e:
        result['transforms'][frame] = {'error': str(e)}
if scans:
    try:
        scan = scans[-1]
        buffer.lookup_transform('map', scan.header.frame_id, rclpy.time.Time.from_msg(scan.header.stamp))
        result['scan_timestamp_transform'] = True
    except Exception as e:
        result['scan_timestamp_transform'] = str(e)
print(json.dumps(result), flush=True)
node.destroy_node()
rclpy.shutdown()
