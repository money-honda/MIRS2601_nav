import json
from bridge_codec import encode
import time
from collections import deque
import rclpy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from tf2_ros import Buffer, TransformListener, TransformException
from scan_projection import planar_pose, project_scan

rclpy.init()
node = rclpy.create_node('map_ssh_stream')
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
subscriptions = []
buffer = Buffer()
listener = TransformListener(buffer, node)
pending = deque(maxlen=10)
for topic, cls, qos in [('/scan', LaserScan, qos_profile_sensor_data), ('/map_dynamic', OccupancyGrid, latched), ('/tf', TFMessage, 100), ('/tf_static', TFMessage, latched)]:
    def callback(msg, topic=topic):
        if topic == '/map_dynamic': topic = '/map'
        print(encode({'topic': topic, 'message': message_to_ordereddict(msg)}), flush=True)
        if topic == '/scan':
            pending.append((msg, time.monotonic()))
    subscriptions.append(node.create_subscription(cls, topic, callback, qos))
def project_pending():
    while pending:
        scan, received = pending[0]
        try:
            stamp = rclpy.time.Time.from_msg(scan.header.stamp)
            laser = buffer.lookup_transform('map', scan.header.frame_id, stamp)
            robot = buffer.lookup_transform('map', 'base_link', stamp)
        except TransformException:
            if time.monotonic() - received > 1:
                pending.popleft()
                continue
            break
        pending.popleft()
        packet = {'header': {'frame_id': 'map', 'stamp': {'sec': scan.header.stamp.sec, 'nanosec': scan.header.stamp.nanosec}}, 'points': project_scan(scan, planar_pose(laser.transform)), 'robot_pose': planar_pose(robot.transform), 'method': 'tf_at_scan_timestamp'}
        print(encode({'topic': '/scan_in_map', 'message': packet}), flush=True)
timer = node.create_timer(.05, project_pending)
try:
    rclpy.spin(node)
finally:
    node.destroy_node()
    rclpy.shutdown()
