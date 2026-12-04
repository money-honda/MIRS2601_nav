"""Read-only scan/guard capture. Never subscribe to raw /cmd_vel or publish."""
import collections
import json
import math
from pathlib import Path
import sys
import time
import urllib.request

ROOT=Path('/home/mirs2601/mirs260x_migration')
sys.path.insert(0,str(ROOT/'tools'))
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from self_filter_model import active_model
from front_obstacle_logic import scan_points,scan_healthy
from robot_geometry import GEOMETRY,motion_clear


def safe_json(value):
    if isinstance(value,float):return value if math.isfinite(value) else None
    if isinstance(value,dict):return {k:safe_json(v) for k,v in value.items()}
    if isinstance(value,(list,tuple)):return [safe_json(v) for v in value]
    return value


def scan_data(message):
    return dict(ranges=list(message.ranges),angle_min=message.angle_min,
                angle_increment=message.angle_increment,range_min=message.range_min,
                range_max=message.range_max,stamp=[message.header.stamp.sec,message.header.stamp.nanosec],
                frame_id=message.header.frame_id)


def main():
    rclpy.init()
    node=rclpy.create_node('rear_cable_stationary_audit')
    model=active_model()
    raw={};filtered={};statuses={};counts=collections.Counter();safe_messages=[];guard_rows=[]
    def scan_cb(kind,message):
        key=(message.header.stamp.sec,message.header.stamp.nanosec)
        (raw if kind=='raw' else filtered)[key]=scan_data(message)
        counts[kind]+=1
    def string_cb(kind,message):
        try:statuses[kind]=json.loads(message.data)
        except ValueError:statuses[kind]={'text':message.data}
        counts[kind]+=1
        if kind=='guard':guard_rows.append(statuses[kind])
    def safe_cb(message):
        safe_messages.append([message.linear.x,message.angular.z])
    subscriptions=[node.create_subscription(LaserScan,'/scan_raw',lambda m:scan_cb('raw',m),qos_profile_sensor_data),
        node.create_subscription(LaserScan,'/scan',lambda m:scan_cb('filtered',m),qos_profile_sensor_data),
        node.create_subscription(String,'/front_stop/status',lambda m:string_cb('guard',m),10),
        node.create_subscription(String,'/scan_self_filter/status',lambda m:string_cb('filter',m),10),
        node.create_subscription(String,'/rc_debug',lambda m:string_cb('rc_debug',m),10),
        node.create_subscription(Twist,'/cmd_vel_safe',safe_cb,10)]
    started=time.monotonic()
    while time.monotonic()-started<12.:
        rclpy.spin_once(node,timeout_sec=.1)
    pose=dict(zip(('x','y','a'),model.laser))
    paired=[];outside_changes=0;masked_counts=collections.Counter();residuals=[]
    for key in sorted(raw.keys()&filtered.keys()):
        source=raw[key];actual=filtered[key]
        expected,indices,per_post=model.filter(source['ranges'],source['angle_min'],source['angle_increment'],source['range_min'],source['range_max'])
        assert len(actual['ranges'])==len(expected)
        differences=[i for i,(a,b) in enumerate(zip(expected,actual['ranges']))
                     if not ((math.isnan(a) and math.isnan(b)) or a==b)]
        outside_changes+=len(differences)
        masked_counts.update(per_post)
        points=scan_points(actual['ranges'],actual['angle_min'],actual['angle_increment'],actual['range_min'],actual['range_max'],pose)
        close=sorted([(GEOMETRY.radial_distance(x,y),x,y) for x,y in points if GEOMETRY.inside_stop_radius(x,y)])
        residuals.extend(close)
        paired.append({'stamp':key,'removed':len(indices),'per_post':per_post,'near_hits':len(close),
                       'healthy':scan_healthy(actual['ranges'],actual['angle_min'],actual['angle_increment'],actual['range_min'],actual['range_max'],pose),
                       'motion_check':motion_clear(points,.1,0.),'unexpected_changes':differences[:20]})
    try:
        with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=3) as response:nav=json.load(response)
    except Exception as error:nav={'error':str(error)}
    result={'at':time.time(),'seconds':time.monotonic()-started,'counts':dict(counts),
            'matched_scans':len(paired),'pairs':paired,'unexpected_filter_changes':outside_changes,
            'total_masked_per_post':dict(masked_counts),'nearest_unmasked_inside_stop':sorted(residuals)[:100],
            'latest':statuses,'guard_motion_reasons':dict(collections.Counter(row.get('motion_reason') for row in guard_rows)),
            'safe_samples':len(safe_messages),'nonzero_safe_samples':sum(abs(v)+abs(w)>1e-9 for v,w in safe_messages),
            'raw_command_publishers':node.count_publishers('/cmd_vel'),'nav':nav,
            'profile_sha256':model.digest,'geometry':vars(GEOMETRY),
            'sample_raw':next(iter(raw.values()),None),'sample_filtered':next(iter(filtered.values()),None),
            'motion_requested':False,'raw_velocity_subscribed':False}
    path=ROOT/'logs'/('rear-cable-stationary-'+time.strftime('%Y%m%d-%H%M%S')+'.json')
    path.write_text(json.dumps(safe_json(result),indent=2,allow_nan=False)+'\n')
    summary={k:result[k] for k in ('counts','matched_scans','unexpected_filter_changes','total_masked_per_post',
             'guard_motion_reasons','safe_samples','nonzero_safe_samples','raw_command_publishers')}
    summary['near_hits_per_scan']=[min((r['near_hits'] for r in paired),default=0),max((r['near_hits'] for r in paired),default=0)]
    summary['healthy_scans']=sum(r['healthy'] for r in paired)
    summary['latest_guard']=statuses.get('guard')
    summary['latest_filter']=statuses.get('filter')
    summary['nav_state']={k:nav.get(k) for k in ('state','active','message','policy_version','geometry')}
    summary['log']=str(path)
    print(json.dumps(safe_json(summary)),flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__=='__main__':main()
