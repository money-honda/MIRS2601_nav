"""Read-only capture of close scan returns; no velocity publisher."""
import json,math,sys,time,collections
from pathlib import Path
sys.path.insert(0,str(Path('tools').resolve()))
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String,Float64MultiArray
from tf2_ros import Buffer,TransformListener,TransformException
from scan_projection import planar_pose
from robot_geometry import GEOMETRY,motion_clear
rclpy.init()
n=rclpy.create_node('readonly_without_posts_recorder')
buffer=Buffer();listener=TransformListener(buffer,n)
pending=collections.deque(maxlen=30);rows=[];guards=[];diag=[];errors=collections.Counter()
def scan(topic,msg):pending.append((topic,msg,time.monotonic()))
def guard(msg):guards.append({'at':time.monotonic(),'value':json.loads(msg.data)})
subs=[n.create_subscription(LaserScan,t,lambda msg,t=t:scan(t,msg),qos_profile_sensor_data) for t in ('/scan','/scan_raw')]
subs += [n.create_subscription(String,'/front_stop/status',guard,10),n.create_subscription(Float64MultiArray,'/rc_debug',lambda msg:diag.append(list(msg.data)),10)]
end=time.monotonic()+40
try:
 while time.monotonic()<end:
  rclpy.spin_once(n,timeout_sec=.02)
  keep=[]
  while pending:
   topic,msg,at=pending.popleft()
   try:p=planar_pose(buffer.lookup_transform('base_link',msg.header.frame_id,rclpy.time.Time.from_msg(msg.header.stamp)).transform)
   except TransformException:
    if time.monotonic()-at<.5:keep.append((topic,msg,at))
    else:errors['transform_timeout']+=1
    continue
   close=[]
   for i,d in enumerate(msg.ranges):
    if not math.isfinite(d) or not msg.range_min<=d<=msg.range_max:continue
    a=p['a']+msg.angle_min+i*msg.angle_increment
    x,y=p['x']+d*math.cos(a),p['y']+d*math.sin(a)
    if math.hypot(x,y)>.6:continue
    close.append({'x':x,'y':y,'range':math.hypot(x,y),'angle_deg':math.degrees(math.atan2(y,x)),'body':GEOMETRY.inside_body(x,y,GEOMETRY.margin),'near':math.hypot(x,y)<=GEOMETRY.other_limit,'index':i})
   rows.append({'topic':topic,'stamp':[msg.header.stamp.sec,msg.header.stamp.nanosec],'at':at,'close':close})
  pending.extend(keep)
 summary={}
 for topic in ('/scan','/scan_raw'):
  rr=[r for r in rows if r['topic']==topic]
  blocked=[r for r in rr if any(p['body'] or p['near'] for p in r['close'])]
  summary[topic]={'scans':len(rr),'blocked_scans':len(blocked),'blocking_examples':[{k:round(v,4) if isinstance(v,float) else v for k,v in p.items()} for r in blocked[:3] for p in r['close'] if p['body'] or p['near']]}
 for key in ('/scan','/scan_raw'):summary[key]['blocking_examples']=summary[key]['blocking_examples'][:6]
 summary['guard_motion_reasons']=dict(collections.Counter(v['value']['motion_reason'] for v in guards))
 summary['nonzero_motor_samples']=sum(any(abs(v[i])>1e-6 for i in (3,4,6,7,8,9)) for v in diag if len(v)>=10)
 summary['raw_cmd_publishers']=[p.node_name for p in n.get_publishers_info_by_topic('/cmd_vel')]
 summary['errors']=dict(errors)
 Path('logs/close-return-without-posts-20261023.json').write_text(json.dumps({'summary':summary,'rows':rows,'guards':guards,'diagnostics':diag},ensure_ascii=False,indent=2))
 print(json.dumps(summary,ensure_ascii=False),flush=True)
finally:n.destroy_node();rclpy.shutdown()
