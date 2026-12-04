"""Observe real scans/status/output; never publish commands or request a goal."""
import json,math,sys,time,urllib.request
from collections import Counter,OrderedDict
from pathlib import Path
ROOT=Path('/home/mirs2601/mirs260x_migration')
sys.path.insert(0,str(ROOT/'tools'))
import rclpy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import String,Float64MultiArray
from rclpy.qos import qos_profile_sensor_data
from self_filter_model import active_model
from front_obstacle_logic import scan_healthy
from live_scan_safety import LiveScan

rclpy.init();n=rclpy.create_node('scan_health_readonly_verification')
assert n.context.get_domain_id()==90
model=active_model();pose=dict(zip(('x','y','a'),model.laser))
raw=OrderedDict();filtered=OrderedDict();seen=set();pairs=[];guards=[];safe=[];diag=[]
def receive(kind,msg):
    key=(msg.header.stamp.sec,msg.header.stamp.nanosec)
    table=raw if kind=='raw' else filtered
    table[key]=msg
    while len(table)>32:table.popitem(last=False)
    if key not in raw or key not in filtered or key in seen:return
    seen.add(key);r,f=raw[key],filtered[key]
    a=(f.ranges,f.angle_min,f.angle_increment,f.range_min,f.range_max,pose)
    row={'stamp':key,'raw_healthy':scan_healthy(r.ranges,r.angle_min,r.angle_increment,r.range_min,r.range_max,pose),
         'filtered_healthy':scan_healthy(*a)}
    try:
        live=LiveScan(*a,source_ranges=r.ranges)
        row.update(verified_healthy=live.healthy,masked_return_count=live.masked_return_count)
    except ValueError as e:row['error']=str(e)
    pairs.append(row)
subs=[n.create_subscription(LaserScan,'/scan_raw',lambda m:receive('raw',m),qos_profile_sensor_data),
      n.create_subscription(LaserScan,'/scan',lambda m:receive('filtered',m),qos_profile_sensor_data),
      n.create_subscription(String,'/front_stop/status',lambda m:guards.append(json.loads(m.data)),10),
      n.create_subscription(Twist,'/cmd_vel_safe',lambda m:safe.append([m.linear.x,m.angular.z]),10),
      n.create_subscription(Float64MultiArray,'/rc_debug',lambda m:diag.append(list(m.data)),10)]
begin=time.monotonic()
try:
    while time.monotonic()-begin<25:rclpy.spin_once(n,timeout_sec=.05)
    with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=3) as f:nav=json.load(f)
    result={'duration_s':time.monotonic()-begin,'paired':len(pairs),
        'raw_unhealthy':sum(not r['raw_healthy'] for r in pairs),
        'filtered_unhealthy':sum(not r['filtered_healthy'] for r in pairs),
        'verified_unhealthy':sum(not r.get('verified_healthy',False) for r in pairs),
        'pair_errors':[r for r in pairs if 'error' in r],
        'guard_count':len(guards),'guard_bad_scan':sum(g['scan_reason'] not in ('clear','front_obstacle') or g['scan_age_s']>.5 for g in guards),
        'guard_health_sources':dict(Counter(g.get('scan_health_source') for g in guards)),
        'guard_any_latched':any(g['latched'] for g in guards),
        'guard_last':guards[-1] if guards else None,
        'safe_count':len(safe),'safe_nonzero':sum(any(not math.isfinite(v) or abs(v)>1e-6 for v in row) for row in safe),
        'diag_count':len(diag),'diag_nonzero_or_wrong_mode':sum(len(row)<13 or row[12]!=0 or any(not math.isfinite(row[i]) or abs(row[i])>1e-6 for i in (3,4,6,7,8,9)) for row in diag),
        'raw_command_publishers':n.count_publishers('/cmd_vel'),
        'safe_publishers':n.count_publishers('/cmd_vel_safe'),'scan_raw_publishers':n.count_publishers('/scan_raw'),
        'navigation':nav,'motion_requested':False}
    package=Path(__file__).resolve().parent
    (package/'verification-pairs.json').write_text(json.dumps(pairs,indent=2))
    (package/'verification-result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print(json.dumps(result,ensure_ascii=False,indent=2))
finally:n.destroy_node();rclpy.shutdown()
