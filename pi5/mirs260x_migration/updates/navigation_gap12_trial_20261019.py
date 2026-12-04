"""One operator-authorized 60 cm pin-navigation trial, monitored and bounded."""
import json,math,time,urllib.request
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from std_msgs.msg import String,Float64MultiArray
BASE='http://127.0.0.1:8767'
def request(op,body=None):
 req=urllib.request.Request(BASE+'/'+op,data=None if body is None else json.dumps(body).encode(),
  headers={} if body is None else {'Content-Type':'application/json'})
 with urllib.request.urlopen(req,timeout=2) as response:return json.load(response)
rclpy.init();node=rclpy.create_node('authorized_gap12_trial_observer')
events=[];states=[];last_guard=None;last_safe=(0.,0.);initial=None;started=False;terminal=None
def record(topic,body):events.append({'at':time.monotonic(),'topic':topic,'value':body})
def guard(msg):
 global last_guard
 last_guard=json.loads(msg.data);record('guard',last_guard)
def safe(msg):
 global last_safe
 last_safe=(msg.linear.x,msg.angular.z);record('safe',last_safe)
node.create_subscription(String,'/front_stop/status',guard,10)
node.create_subscription(Twist,'/cmd_vel_safe',safe,10)
node.create_subscription(Twist,'/cmd_vel',lambda m:record('requested',[m.linear.x,m.angular.z]),10)
node.create_subscription(Float64MultiArray,'/rc_debug',lambda m:record('rc_debug',list(m.data)),10)
try:
 deadline=time.monotonic()+1.5
 while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.025)
 assert last_guard is not None and not last_guard.get('latched',True),'Stop guard unavailable or latched'
 state=request('status');assert not state['active'];initial=state['pose'];assert initial is not None
 goal={'x':initial['x']+.6*math.cos(initial['a']),'y':initial['y']+.6*math.sin(initial['a'])}
 preview=request('preview',goal);assert preview['ok'] and preview['travel_direction']=='forward'
 path=preview['path'];assert sum(math.dist(a,b) for a,b in zip(path,path[1:]))<=.8,'Unexpected detour'
 result=request('start',{'plan_id':preview['plan_id']});assert result['ok'];started=True
 key={'run_id':result['run_id'],'lease':result['lease']};seq=0;begin=time.monotonic();wait_since=None
 print('60 cm trial started; monitored stop and 12 second deadline.',flush=True)
 while time.monotonic()-begin<12:
  rclpy.spin_once(node,timeout_sec=.025)
  state=request('status');states.append({'at':time.monotonic(),'status':state})
  if not state['active']:terminal=state;break
  if last_guard and last_guard.get('latched'):raise RuntimeError('Stop guard latched')
  pose=state.get('pose')
  if pose and math.dist((initial['x'],initial['y']),(pose['x'],pose['y']))>.85:raise RuntimeError('Travel bound exceeded')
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
 out={'initial':initial,'terminal':terminal,'final':final,'last_safe':last_safe,'last_guard':last_guard,'states':states,'events':events}
 path=Path(__file__).resolve().parents[1]/'logs/post-gap12-authorized-trial-20261019.json'
 path.write_text(json.dumps(out,ensure_ascii=False,indent=2))
 print(json.dumps({k:v for k,v in out.items() if k not in ('events','states')},ensure_ascii=False))
 node.destroy_node();rclpy.shutdown()
