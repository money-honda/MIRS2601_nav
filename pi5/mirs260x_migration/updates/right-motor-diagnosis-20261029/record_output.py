import json,time,pathlib,urllib.request,math
import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray,String
root=pathlib.Path('/home/mirs2601/mirs260x_migration')
out=root/'updates/right-motor-diagnosis-20261029'
path=out/('capture-'+time.strftime('%H%M%S')+'.jsonl')
rclpy.init();node=rclpy.create_node('read_only_right_motor_capture')
counts={'diag':0,'safe':0,'guard':0};active={'diag':0,'safe':0};last={};stopped=False
with path.open('w',buffering=1) as log:
 def save(kind,data):
  counts[kind]+=1;last[kind]=data
  if kind=='diag' and len(data)>=10 and any(abs(data[i])>1e-6 for i in (3,4,6,7,8,9)):active[kind]+=1
  if kind=='safe' and any(abs(x)>1e-6 for x in data):active[kind]+=1
  log.write(json.dumps({'at':time.time(),'kind':kind,'data':data})+'\n')
 subs=[node.create_subscription(Float64MultiArray,'/rc_debug',lambda m:save('diag',list(m.data)),qos_profile_sensor_data),
       node.create_subscription(Twist,'/cmd_vel_safe',lambda m:save('safe',[m.linear.x,m.angular.z]),qos_profile_sensor_data),
       node.create_subscription(String,'/front_stop/status',lambda m:save('guard',json.loads(m.data)),10)]
 print('READ_ONLY_CAPTURE_READY',str(path),flush=True)
 until=time.monotonic()+180
 try:
  while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.1)
 except KeyboardInterrupt:stopped=True
 finally:
  report={'path':str(path),'counts':counts,'active_counts':active,'last':last,'interrupted':stopped,
          'publisher_counts':{p:node.count_publishers(p) for p in ('/cmd_vel','/cmd_vel_safe')}}
  (out/'capture-summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
  node.destroy_node();rclpy.shutdown()
  print('CAPTURE_DONE',counts,active,flush=True)
