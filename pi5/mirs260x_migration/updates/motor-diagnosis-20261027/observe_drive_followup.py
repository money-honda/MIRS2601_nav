"""Read-only bounded capture. No raw /cmd_vel subscription, no command publisher."""
import json,math,time,urllib.request
from pathlib import Path
import rclpy
from std_msgs.msg import Float64MultiArray,String
from geometry_msgs.msg import Twist
ROOT=Path('/home/mirs2601/mirs260x_migration');HERE=ROOT/'updates/motor-diagnosis-20261027'
rclpy.init();node=rclpy.create_node('motor_command_readonly_observer')
latest={};counts={};history=[]
def receive(name,data):
    latest[name]={'at':time.monotonic(),'data':data};counts[name]=counts.get(name,0)+1
subs=[node.create_subscription(Float64MultiArray,'/rc_debug',lambda m:receive('diag',list(m.data)),10),
      node.create_subscription(Twist,'/cmd_vel_safe',lambda m:receive('safe',[m.linear.x,m.angular.z]),10),
      node.create_subscription(String,'/front_stop/status',lambda m:receive('guard',json.loads(m.data)),10),
      node.create_subscription(Float64MultiArray,'/vlt',lambda m:receive('voltage_unverified',list(m.data)),10)]
start=time.monotonic();last_write=0.;last_nav=0.;nav={}
try:
    with (HERE/'drive-observation-followup.jsonl').open('w') as log:
        while time.monotonic()-start<900:
            rclpy.spin_once(node,timeout_sec=.02);now=time.monotonic()
            if now-last_nav>.5:
                try:
                    with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=.4) as r:nav=json.load(r)
                except Exception as error:nav={'error':str(error)}
                last_nav=now
            if now-last_write<.1:continue
            row={'at':time.time(),'elapsed':now-start,'latest':latest,'nav':nav,
                 'raw_command_publishers':node.count_publishers('/cmd_vel'),
                 'safe_publishers':node.count_publishers('/cmd_vel_safe')}
            log.write(json.dumps(row,ensure_ascii=False,allow_nan=False)+'\n');log.flush()
            last_write=now
            if latest.get('diag'):history.append(latest['diag']['data'])
except KeyboardInterrupt:pass
finally:
    result={'counts':counts,'seconds':time.monotonic()-start,'raw_velocity_subscribed':False,'motion_published':False,
            'nonzero_diag_rows':sum(len(d)>=10 and any(abs(d[i])>1e-6 for i in (3,4,6,7,8,9)) for d in history)}
    (HERE/'observation-followup-summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result),flush=True)
    node.destroy_node();rclpy.shutdown()
