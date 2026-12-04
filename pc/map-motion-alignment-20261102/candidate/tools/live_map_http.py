"""Read-only ROS map/scan export, reachable only over a loopback SSH tunnel."""
import gzip,json,math,threading,time
from collections import deque
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy,qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer,TransformListener,TransformException
from rosidl_runtime_py.convert import message_to_ordereddict
from scan_projection import planar_pose
from scan_display_projection import project_motion_scan,scan_timing

def main():
 rclpy.init();node=rclpy.create_node('live_map_http_readonly')
 # This Pi runs SLLIDAR with inverted=false, which reverses the time order.
 node.declare_parameter('scan_time_order','reverse')
 time_order=node.get_parameter('scan_time_order').value
 if time_order not in ('forward','reverse'):raise ValueError('Invalid scan_time_order')
 lock=threading.Lock();pending=deque(maxlen=10);buffer=Buffer();listener=TransformListener(buffer,node)
 state={'map':None,'scan':None,'scan_in_map':None,'scan_in_map_received_at':0,
  'transforms':{},'received_at':0,'map_received_at':0,'scan_received_at':0}
 latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
 def callback(msg,topic):
  now=time.time();data=message_to_ordereddict(msg)
  with lock:
   state['received_at']=now
   if topic=='/map_dynamic':state['map']=data;state['map_received_at']=now
   elif topic=='/scan':
    data['ranges']=[v if math.isfinite(v) else None for v in data['ranges']]
    data['intensities']=[];state['scan']=data;state['scan_received_at']=now
    pending.append((msg,time.monotonic()))
   else:
    for transform in data['transforms']:state['transforms'][transform['child_frame_id']]=transform
 subscriptions=[]
 for topic,cls,qos in [('/map_dynamic',OccupancyGrid,latched),('/scan',LaserScan,qos_profile_sensor_data),
   ('/tf',TFMessage,100),('/tf_static',TFMessage,latched)]:
  subscriptions.append(node.create_subscription(cls,topic,lambda msg,topic=topic:callback(msg,topic),qos))
 def project_pending():
  while pending:
   scan,received=pending[0]
   try:
    start_ns,end_ns=scan_timing(scan)
    age=(node.get_clock().now().nanoseconds-start_ns)*1e-9
    if age>.5 or age<-.1:
     pending.popleft();continue
    def lookup(target,source,ns):
     return planar_pose(buffer.lookup_transform(target,source,rclpy.time.Time(nanoseconds=ns)).transform)
    packet=project_motion_scan(scan,lookup,time_order)
   except ValueError:
    pending.popleft();continue
   except TransformException:
    if time.monotonic()-received>1:pending.popleft();continue
    break
   pending.popleft()
   with lock:state['scan_in_map']=packet;state['scan_in_map_received_at']=time.time()
 timer=node.create_timer(.05,project_pending)
 class Handler(BaseHTTPRequestHandler):
  def do_GET(self):
   if self.path!='/state':self.send_error(404);return
   with lock:payload=json.dumps({**state,'server_time':time.time(),'server_name':'live_map_http_readonly'},allow_nan=False,separators=(',',':')).encode()
   compressed='gzip' in self.headers.get('Accept-Encoding','')
   if compressed:payload=gzip.compress(payload,compresslevel=1)
   self.send_response(200);self.send_header('Content-Type','application/json');self.send_header('Cache-Control','no-store')
   if compressed:self.send_header('Content-Encoding','gzip')
   self.send_header('Content-Length',str(len(payload)));self.end_headers()
   try:self.wfile.write(payload)
   except (BrokenPipeError,ConnectionResetError):pass
  def log_message(self,*args):pass
 server=ThreadingHTTPServer(('127.0.0.1',8768),Handler)
 threading.Thread(target=server.serve_forever,daemon=True).start()
 print('Read-only map export ready at 127.0.0.1:8768',flush=True)
 try:rclpy.spin(node)
 except KeyboardInterrupt:pass
 finally:
  server.shutdown();server.server_close();node.destroy_node()
  if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
