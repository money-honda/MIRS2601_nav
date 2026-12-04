"""Stop-only safeguard for a USER-started calibration; never starts movement."""
import json,time,urllib.request
from pathlib import Path
import rclpy
from geometry_msgs.msg import Twist
HERE=Path(__file__).resolve().parent
rclpy.init();node=rclpy.create_node('stop_only_manual_turn_guard');latest=[0.,0.];last_at=0.;samples=0
report={'motion_started_by_agent':False,'operation':'stop_only','target_seconds':2.0}
def stop(reason):
 request=urllib.request.Request('http://127.0.0.1:8767/stop',data=b'{}',headers={'Content-Type':'application/json'})
 with urllib.request.urlopen(request,timeout=1) as f:response=json.load(f)
 report.setdefault('stop_requests',[]).append({'at':time.time(),'reason':reason,'response':response})
def sample(m):
 global latest,last_at,samples
 latest=[m.linear.x,m.angular.z];last_at=time.monotonic();samples+=1
sub=node.create_subscription(Twist,'/cmd_vel_safe',sample,10)
began=time.monotonic();armed=False;first_turn=None;requested=None
try:
 while time.monotonic()-began<180:
  rclpy.spin_once(node,timeout_sec=.02);now=time.monotonic()
  if not armed and samples>=10 and now-last_at<.5:
   if latest!=[0.,0.] or node.count_publishers('/cmd_vel')!=0:raise RuntimeError('Must arm at rest')
   armed=True;report['armed_at']=time.time();(HERE/'stop-monitor-ready.json').write_text(json.dumps(report,indent=2));print('ARMED',flush=True)
  if not armed:continue
  if abs(latest[0])>1e-6:
   if requested is None:stop('unexpected_translation');requested=now
  if abs(latest[1])>1e-6 and first_turn is None:
   first_turn=now;report['first_turn_at']=time.time()
  if first_turn is not None and now-first_turn>=2.0 and requested is None:
   stop('two_seconds');requested=now
  if requested is not None:
   if now-requested>1. and latest==[0.,0.] and now-last_at<.5 and node.count_publishers('/cmd_vel')==0:
    report['finished_zero']=True;break
   if now-requested>.4 and latest!=[0.,0.] and int((now-requested)*5)%2==0:stop('retry_stop')
 else:stop('arm_expired');report['expired']=True
except Exception as error:
 report['error']=str(error)
 try:stop('monitor_error')
 except Exception as e:report['stop_error']=str(e)
finally:
 (HERE/'stop-monitor-result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
 node.destroy_node();rclpy.shutdown()
print(json.dumps(report,ensure_ascii=False),flush=True)
