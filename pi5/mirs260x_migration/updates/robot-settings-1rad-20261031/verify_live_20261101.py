"""Read-only verification: no motion publisher and no raw velocity subscriber."""
import collections,json,math,sys,time,urllib.request
from pathlib import Path
ROOT=Path('/home/mirs2601/mirs260x_migration')
P=ROOT/'updates/robot-settings-1rad-20261031'
sys.path.insert(0,str(ROOT/'tools'))
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import String,Float64MultiArray
from self_filter_model import active_model
from live_scan_safety import LiveScan
from mirs_command import processes,EXECUTABLES
rclpy.init();node=rclpy.create_node('settings1rad_live_read_only_verify')
raw={};filtered={};guards=[];profiles=[];safe=[];diag=[]
def key(msg):return (msg.header.stamp.sec,msg.header.stamp.nanosec)
subs=[node.create_subscription(LaserScan,'/scan_raw',lambda m:raw.__setitem__(key(m),m),qos_profile_sensor_data),
 node.create_subscription(LaserScan,'/scan',lambda m:filtered.__setitem__(key(m),m),qos_profile_sensor_data),
 node.create_subscription(String,'/front_stop/status',lambda m:guards.append(json.loads(m.data)),10),
 node.create_subscription(String,'/scan_self_filter/status',lambda m:profiles.append(json.loads(m.data)),10),
 node.create_subscription(Twist,'/cmd_vel_safe',lambda m:safe.append((m.linear.x,m.angular.z)),10),
 node.create_subscription(Float64MultiArray,'/rc_debug',lambda m:diag.append(list(m.data)),10)]
model=active_model();pose=dict(zip(('x','y','a'),model.laser));started=time.monotonic();counts=collections.Counter()
try:
 while time.monotonic()-started<10.:
  rclpy.spin_once(node,timeout_sec=.05)
  if node.count_publishers('/cmd_vel')!=0:raise RuntimeError('Motion publisher appeared; read-only verification aborted')
 pairs=sorted(raw.keys()&filtered.keys());bad=0;healthy=0;remaining_post_hits=0
 for stamp in pairs:
  source=raw[stamp];actual=filtered[stamp]
  assert source.header.frame_id==actual.header.frame_id
  for field in ('angle_min','angle_max','angle_increment','scan_time','time_increment','range_min','range_max'):
   assert getattr(source,field)==getattr(actual,field),field
  expected,indices,per_region=model.filter(source.ranges,source.angle_min,source.angle_increment,source.range_min,source.range_max)
  assert len(expected)==len(actual.ranges)
  bad+=sum(not ((math.isnan(a) and math.isnan(b)) or a==b) for a,b in zip(expected,actual.ranges))
  counts.update(per_region)
  live=LiveScan(actual.ranges,actual.angle_min,actual.angle_increment,actual.range_min,actual.range_max,pose,source_ranges=source.ranges)
  healthy+=int(live.healthy)
  remaining_post_hits+=sum(any(p.contains(x,y,model.margin) for p in model.posts) for x,y in live.points)
 assert len(pairs)>=30 and healthy==len(pairs) and bad==0 and remaining_post_hits==0
 assert len(safe)>=60 and all(math.isfinite(v+w) and v==w==0. for v,w in safe)
 assert len(diag)>=30 and all(len(d)>=13 and d[12]==0. and all(math.isfinite(d[i]) and d[i]==0. for i in (3,4,6,7,8,9)) for d in diag)
 assert guards and all(g['latched'] is False and g['max_angular_speed_rad_s']==1. and g['output_linear']==g['output_angular']==0. for g in guards)
 assert profiles and profiles[-1]['profile_sha256']==model.digest
 assert all(p.mask_radius_m==.04 for p in model.posts)
 with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=3) as response:nav=json.load(response)
 assert nav['active'] is False and nav['motion_settings_match'] and nav['max_angular_speed_rad_s']==1.
 with urllib.request.urlopen('http://127.0.0.1:8768/state',timeout=3) as response:export=json.load(response)
 export_scan_age=export['server_time']-export['scan_received_at']
 assert export_scan_age<.5 and export['map'] is not None
 report={'success':True,'seconds':time.monotonic()-started,'raw_count':len(raw),'filtered_count':len(filtered),'matched_scans':len(pairs),'healthy_scans':healthy,'unexpected_filter_changes':bad,'remaining_hits_in_post_circles':remaining_post_hits,'masked_per_region':dict(counts),'safe_samples':len(safe),'esp_samples':len(diag),'all_outputs_zero':True,'raw_command_publishers':0,'guard_latched':False,'profile_sha256':model.digest,'max_angular_speed_rad_s':1.,'provisional_turn_deg_s':nav['coarse_estimated_turn_deg_s'],'person_stop_distance_m':1.,'person_controller_running':processes('camera_lidar_navigation.py'),'obstacle_stop_enabled':nav['obstacle_stop_enabled'],'encoder_enabled':nav['encoder_enabled'],'export_scan_age_s':export_scan_age,'processes':{kind:processes(exe) for kind,exe in EXECUTABLES.items()},'boot_id':Path('/proc/sys/kernel/random/boot_id').read_text().strip(),'motion_requested':False,'raw_velocity_subscribed':False}
 (P/'live-verification-20261101.json').write_text(json.dumps(report,indent=2)+'\n')
 print('LIVE_VERIFIED',json.dumps(report))
finally:node.destroy_node();rclpy.shutdown()
