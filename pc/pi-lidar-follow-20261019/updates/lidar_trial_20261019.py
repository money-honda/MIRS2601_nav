"""Bounded operator trial; only the follower service can enable motion."""
import argparse,json,math,subprocess,sys,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger
ROOT=Path('/home/mirs2601/mirs260x_migration')
class Observer(Node):
 def __init__(self):
  super().__init__('bounded_person_trial_observer')
  self.status=None;self.status_at=0.;self.safe=[];self.rows=[];self.safe_at=0.
  self.create_subscription(String,'/lidar_follow/status',self.on_status,10)
  self.create_subscription(Twist,'/cmd_vel_safe',self.on_safe,10)
 def on_status(self,m):
  self.status=json.loads(m.data);self.status_at=time.monotonic();self.rows.append(self.status)
 def on_safe(self,m):
  self.safe.append([time.monotonic(),m.linear.x,m.angular.z]);self.safe_at=time.monotonic()
 def spin(self,seconds):
  end=time.monotonic()+seconds
  while time.monotonic()<end:rclpy.spin_once(self,timeout_sec=.05)
 def call(self,name):
  c=self.create_client(Trigger,name)
  try:
   if not c.wait_for_service(timeout_sec=3):raise RuntimeError('Service unavailable: '+name)
   f=c.call_async(Trigger.Request());end=time.monotonic()+4
   while not f.done() and time.monotonic()<end:rclpy.spin_once(self,timeout_sec=.05)
   if not f.done():raise RuntimeError('Service timeout: '+name)
   r=f.result()
   if not r.success:raise RuntimeError(r.message)
   return r.message
  finally:self.destroy_client(c)
 def stopped(self):
  requested=time.monotonic();self.call('/lidar_follow/stop');end=time.monotonic()+8
  while time.monotonic()<end:
   rclpy.spin_once(self,timeout_sec=.05);now=time.monotonic()
   s=self.status or {};recent=[v for t,*v in self.safe if t>now-.5]
   if now-requested>=1 and self.status_at>requested and bool(recent) and all(abs(v)+abs(w)<1e-6 for v,w in recent) and not s.get('armed',True) and not s.get('motion_enabled',True) and self.count_publishers('/cmd_vel')==0:return True
  return False
 def fresh(self):
  s=self.status or {};now=time.monotonic()
  return now-self.status_at<.5 and now-self.safe_at<.5 and s.get('map_fresh') and s.get('guard_fresh') and s.get('scan_age_s',99)<=.5 and s.get('slam_pose_age_s',99)<=2.5
def save(n,kind,result):
 p=ROOT/'logs'/('lidar-follow-'+kind+'-20261019-'+time.strftime('%H%M%S')+'.json')
 p.write_text(json.dumps({'result':result,'statuses':n.rows,'safe':n.safe},ensure_ascii=False,indent=2))
 (ROOT/'logs'/('lidar-follow-'+kind+'-latest-20261019.json')).write_text(json.dumps(result,ensure_ascii=False,indent=2))
 print(kind.upper(),json.dumps(result,ensure_ascii=False),'LOG',p,flush=True)
def preview(n):
 wait_until=time.monotonic()+8
 while not n.fresh() and time.monotonic()<wait_until:rclpy.spin_once(n,timeout_sec=.05)
 assert n.fresh() and n.count_publishers('/cmd_vel')==0
 assert n.safe and all(abs(v)+abs(w)<1e-6 for _,v,w in n.safe)
 assert not n.status['armed'] and not n.status['motion_enabled']
 n.call('/lidar_follow/arm');ack_until=time.monotonic()+1.2
 while not (n.status or {}).get('armed') and time.monotonic()<ack_until:rclpy.spin_once(n,timeout_sec=.05)
 assert n.status and n.status.get('armed'),'Arm status did not arrive'
 print('ARMED_PREVIEW_NO_MOTION',flush=True)
 start=time.monotonic();stable=None;track=None;result={'ready':False};counts={}
 try:
  while time.monotonic()-start<75:
   rclpy.spin_once(n,timeout_sec=.05);s=n.status or {}
   assert n.count_publishers('/cmd_vel')==0 and not s.get('motion_enabled',False)
   assert all(abs(v)+abs(w)<1e-6 for _,v,w in n.safe[-10:])
   state=s.get('state');counts[state]=counts.get(state,0)+1
   if not s.get('armed',True):break
   current=s.get('track_id')
   valid=n.fresh() and state=='preview' and current and s.get('target',{}).get('state')=='tracking' and s.get('preview_linear_mps',0)>0 and abs(s.get('preview_linear_mps',99))<=.10001 and abs(s.get('preview_angular_rps',99))<=.25001
   if valid:
    if track!=current:track=current;stable=time.monotonic()
    if stable is None:stable=time.monotonic()
    if time.monotonic()-stable>=3:
     result={'ready':True,'track_id':current,'status':s,'state_counts':counts,'raw_cmd_publishers':0,'safe_all_zero':True};return result
   else:stable=None
  result={'ready':False,'status':n.status,'state_counts':counts,'reason':'preview_not_ready'};return result
 finally:
  if not result['ready']:result['stopped_confirmed']=n.stopped()
  save(n,'corner-preselect',result)
def motion(n,expected):
 wait_until=time.monotonic()+8
 while time.monotonic()<wait_until:
  rclpy.spin_once(n,timeout_sec=.05);s=n.status or {}
  if n.fresh() and s.get('state')=='preview' and s.get('track_id')==expected and s.get('preview_linear_mps',0)>0:break
 s=n.status or {}
 assert n.fresh() and s.get('armed') and not s.get('motion_enabled') and s.get('track_id')==expected
 assert s.get('state')=='preview' and s.get('preview_linear_mps',0)>0
 assert n.count_publishers('/cmd_vel')==0 and n.count_publishers('/cmd_vel_safe')==1
 # Subscribe to safe output only. An extra raw command subscriber would violate
 # the follower's required single guard connection.
 assert n.count_subscribers('/cmd_vel')==1
 log=(ROOT/'logs/lidar-follow-trial-watchdog-20261019.log').open('ab')
 watchdog=subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'watchdog'],cwd=ROOT,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True);log.close()
 result={'enabled':False,'expected_track_id':expected,'stopped_confirmed':False}
 try:
  result['enable_message']=n.call('/lidar_follow/enable_motion');result['enabled']=True;print('MOTION_ENABLED_LOW_SPEED',expected,flush=True)
  start=time.monotonic();moving_at=None;hold_at=None;reason='deadline_25s'
  while time.monotonic()-start<25:
   rclpy.spin_once(n,timeout_sec=.05);s=n.status or {};now=time.monotonic()
   if now-n.status_at>.5 or now-n.safe_at>.5:reason='telemetry_stale';break
   if n.safe:
    _,v,w=n.safe[-1]
    if abs(v)>.10001 or abs(w)>.25001:reason='output_limit';break
    if abs(v)+abs(w)>1e-6 and moving_at is None:moving_at=now
   if s.get('track_id')!=expected or not s.get('armed'):reason='target_disarmed_or_changed';break
   if s.get('state')=='error':reason='follower_error';break
   if moving_at is not None and now-moving_at>=15:reason='motion_limit_15s';break
   if moving_at is not None and s.get('state')=='holding':
    if hold_at is None:hold_at=now
    if now-hold_at>=1:reason='distance_hold';break
   else:hold_at=None
  result.update(reason=reason,moving_observed=moving_at is not None,last_status=n.status,max_safe_linear=max((abs(v) for _,v,w in n.safe),default=0),max_safe_angular=max((abs(w) for _,v,w in n.safe),default=0))
 finally:
  try:result['stopped_confirmed']=n.stopped()
  except Exception as error:result['stop_error']=str(error)
  if result['stopped_confirmed']:watchdog.terminate()
  save(n,'corner-motion',result)
 return result
def main():
 p=argparse.ArgumentParser();p.add_argument('mode',choices=['preview','motion','watchdog','stop']);p.add_argument('--track-id');a=p.parse_args()
 if a.mode=='watchdog':time.sleep(30)
 rclpy.init();n=Observer()
 try:
  if a.mode=='preview':preview(n)
  elif a.mode=='motion':
   assert a.track_id;motion(n,a.track_id)
  else:print('STOP_CONFIRMED',n.stopped(),flush=True)
 finally:
  n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
