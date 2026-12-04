import json
import sys
import math
import time
import threading
from bridge_codec import decode
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from pathlib import Path
import rclpy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rosidl_runtime_py.set_message import set_message_fields

rclpy.init()
node = rclpy.create_node('map_ssh_relay')
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
types = {'/scan': LaserScan, '/map': OccupancyGrid, '/tf': TFMessage, '/tf_static': TFMessage}
publishers = {topic: node.create_publisher(cls, topic, latched if topic in ('/map', '/tf_static') else 100) for topic, cls in types.items()}
counts = {topic: 0 for topic in types}
state = {'map': None, 'scan': None, 'scan_in_map': None, 'scan_in_map_received_at': 0, 'transforms': {}, 'received_at': 0, 'map_received_at': 0}
lock = threading.Lock()
class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == '/state':
            with lock:
                body = json.dumps(state, allow_nan=False).encode()
            mime = 'application/json'
        elif self.path in ('/', '/index.html'):
            body = Path('/home/money/lidar-pc-view/live-map.html').read_bytes()
            mime = 'text/html; charset=utf-8'
        else:
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header('Content-Type', mime)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)
    def log_message(self, *args):
        pass
server = ThreadingHTTPServer(('127.0.0.1', 8765), Handler)
threading.Thread(target=server.serve_forever, daemon=True).start()
snapshot = Path('/mnt/c/Users/money/.codex/.chatgpt-projects/g-p-6abde60f6878819188153300a7a7865d/outputs/live-map-state.json')
last_snapshot = 0
print('relay ready', file=sys.stderr, flush=True)
for line in sys.stdin:
    try:
        packet = decode(json.loads(line))
        topic = packet['topic']
        now = time.time()
        with lock:
            state['received_at'] = now
            if topic == '/map':
                state['map'] = packet['message']
                state['map_received_at'] = now
            elif topic == '/scan':
                scan = dict(packet['message'])
                scan['ranges'] = [x if math.isfinite(x) else None for x in scan['ranges']]
                scan['intensities'] = []
                state['scan'] = scan
            elif topic == '/scan_in_map':
                state['scan_in_map'] = packet['message']
                state['scan_in_map_received_at'] = now
            else:
                for transform in packet['message']['transforms']:
                    state['transforms'][transform['child_frame_id']] = transform
            if now - last_snapshot >= .5:
                temporary = snapshot.with_suffix('.tmp')
                temporary.write_text(json.dumps(state, allow_nan=False), encoding='utf-8')
                try:
                    temporary.replace(snapshot)
                except PermissionError:
                    # Windows readers can briefly prevent replacement on the shared drive.
                    # Keep streaming and retry on a later packet instead of terminating.
                    last_snapshot = now - .45
                else:
                    last_snapshot = now
        if topic == '/scan_in_map':
            continue
        msg = types[topic]()
        set_message_fields(msg, packet['message'])
        publishers[topic].publish(msg)
        counts[topic] += 1
        if counts[topic] == 1 or (topic == '/scan' and counts[topic] % 100 == 0):
            print(json.dumps(counts), file=sys.stderr, flush=True)
        rclpy.spin_once(node, timeout_sec=0)
    except (ValueError, TypeError, KeyError) as error:
        print(str(error), file=sys.stderr, flush=True)
node.destroy_node()
server.shutdown()
rclpy.shutdown()
