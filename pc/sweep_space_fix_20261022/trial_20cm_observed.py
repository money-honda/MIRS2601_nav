"""One operator-authorized 20 cm trial with independent encoder bounds."""
import json,math,time,urllib.request
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from std_msgs.msg import String,Float64MultiArray,Int32MultiArray
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer,TransformListener,TransformException

BASE='http://127.0.0.1:8767'
def request(op,body=None):
 req=urllib.request.Request(BASE+'/'+op,data=None if body is None else json.dumps(body).encode(),
  headers={} if body is None else {'Content-Type':'application/json'})
 with urllib.request.urlopen(req,timeout=2) as response:return json.load(response)
rclpy.init();node=rclpy.create_node('authorized_observed_trial_observer')
events=[];states=[];last_guard=None;last_safe=(0.,0.);initial=None;started=False;terminal=None
last_enc=None;initial_enc=None;last_diag=None
def record(topic,body):events.append({'at':time.monotonic(),'topic':topic,'value':body})
def guard(msg):
 global last_guard
 last_guard=json.loads(msg.data);record('guard',last_guard)
def safe(msg):
 global last_safe
 last_safe=(msg.linear.x,msg.angular.z);record('safe',last_safe)
node.create_subscription(String,'/front_stop/status',guard,10)
node.create_subscription(Twist,'/cmd_vel_safe',safe,10)
def encoder(msg):
 global last_enc
 last_enc=list(msg.data);record('encoder',last_enc)
def diagnostic(msg):
 global last_diag
 last_diag=list(msg.data);record('rc_debug',last_diag)
node.create_subscription(Int32MultiArray,'/encoder',encoder,qos_profile_sensor_data)
node.create_subscription(Float64MultiArray,'/rc_debug',diagnostic,10)
scan_buffer=Buffer();scan_listener=TransformListener(scan_buffer,node)
def observe_scan(msg):
 try:
  tf=scan_buffer.lookup_transform('base_link',msg.header.frame_id,rclpy.time.Time.from_msg(msg.header.stamp)).transform
 except TransformException:return
 q=tf.rotation;a=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
 close=[]
 for i,d in enumerate(msg.ranges):
  if not math.isfinite(d) or not msg.range_min<=d<=msg.range_max:continue
  b=a+msg.angle_min+i*msg.angle_increment
  x,y=tf.translation.x+d*math.cos(b),tf.translation.y+d*math.sin(b)
  if math.hypot(x,y)<=.6:close.append([x,y])
 record('close_scan',{'stamp':[msg.header.stamp.sec,msg.header.stamp.nanosec],'points':close})
node.create_subscription(LaserScan,'/scan',observe_scan,qos_profile_sensor_data)

try:
 deadline=time.monotonic()+6
 while time.monotonic()<deadline:
  rclpy.spin_once(node,timeout_sec=.025)
  if last_guard is not None and last_enc is not None and last_diag is not None:break
 assert last_guard is not None and not last_guard.get('latched',True),'Stop guard unavailable or latched'
 assert last_enc is not None and last_diag is not None,'Encoder/diagnostic unavailable'
 assert all(abs(last_diag[i])<1e-6 for i in (3,4,6,7,8,9)),'Motor command already active'
 initial_enc=list(last_enc)
 state=request('status');assert not state['active'];initial=state['pose'];assert initial is not None
 goal={'x':initial['x']+.2*math.cos(initial['a']),'y':initial['y']+.2*math.sin(initial['a'])}
 preview=request('preview',goal);assert preview['ok'] and preview['travel_direction']=='forward'
 path=preview['path'];assert sum(math.dist(a,b) for a,b in zip(path,path[1:]))<=.35,'Unexpected detour'
 result=request('start',{'plan_id':preview['plan_id']});assert result['ok'];started=True
 key={'run_id':result['run_id'],'lease':result['lease']};seq=0;begin=time.monotonic();wait_since=None
 print('20 cm trial started; encoder/stop monitoring and 8 second deadline.',flush=True)
 while time.monotonic()-begin<8:
  rclpy.spin_once(node,timeout_sec=.025)
  state=request('status');states.append({'at':time.monotonic(),'status':state})
  if not state['active']:terminal=state;break
  if last_guard and last_guard.get('latched'):raise RuntimeError('Stop guard latched')
  pose=state.get('pose')
  if pose and math.dist((initial['x'],initial['y']),(pose['x'],pose['y']))>.4:raise RuntimeError('Travel bound exceeded')
  if last_enc is not None:
   wheel=[(last_enc[i]-initial_enc[i])*2*math.pi*.04/4096 for i in (0,1)]
   if abs(wheel[0]-wheel[1])>.035:raise RuntimeError('Wheel mismatch exceeded 3.5 cm')
   if max(abs(v) for v in wheel)>.35:raise RuntimeError('Wheel travel bound exceeded')
   if last_diag[3]>0 and last_diag[4]>0 and min(wheel)<-.012:raise RuntimeError('Wheel reverse detected during forward command')
  if state['state']=='waiting_obstacle':
   if wait_since is None:wait_since=time.monotonic()
   if time.monotonic()-wait_since>3:raise RuntimeError('Obstacle wait exceeded 3 seconds; no retry')
  else:wait_since=None
  seq+=1;request('heartbeat',{**key,'seq':seq})
  end=time.monotonic()+.075
  while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.01)
 if terminal is None:raise RuntimeError('Trial deadline reached')
except Exception as error:
 terminal={'error':str(error)}
finally:
 if started:
  try:
   current=request('status')
   if current['active']:request('stop',{})
  except Exception as error:record('stop_request_error',str(error))
 end=time.monotonic()+1.2
 while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.025)
 try:final=request('status')
 except Exception as error:final={'error':str(error)}
 out={'initial':initial,'initial_encoder':initial_enc,'final_encoder':last_enc,'terminal':terminal,'final':final,'last_safe':last_safe,'last_guard':last_guard,'states':states,'events':events}
 path=Path(__file__).resolve().parents[1]/'logs/sweep-space-observed-trial-20261022.json'
 path.write_text(json.dumps(out,ensure_ascii=False,indent=2))
 print(json.dumps({k:v for k,v in out.items() if k not in ('events','states')},ensure_ascii=False))
 node.destroy_node();rclpy.shutdown()
