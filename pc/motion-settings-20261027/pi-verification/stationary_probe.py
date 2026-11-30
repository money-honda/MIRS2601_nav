"""Read-only observations before/after a firmware change. Never commands motion."""
import json,math,sys,time,urllib.request
from pathlib import Path
ROOT=Path('/home/mirs2601/mirs260x_migration')
sys.path.insert(0,str(ROOT/'tools'))
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64MultiArray,Int32MultiArray,String
from geometry_msgs.msg import Twist,PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
rclpy.init();node=rclpy.create_node('no_encoder_stationary_probe')
rows={k:[] for k in ('diag','encoder','guard','safe','scan','pose','odom','vel')}
def add(kind,value):rows[kind].append((time.monotonic(),value))
subs=[node.create_subscription(Float64MultiArray,'/rc_debug',lambda m:add('diag',list(m.data)),10),
    node.create_subscription(Int32MultiArray,'/encoder',lambda m:add('encoder',list(m.data)),10),
    node.create_subscription(Float64MultiArray,'/vel',lambda m:add('vel',[None if not math.isfinite(x) else x for x in m.data]),10),
    node.create_subscription(String,'/front_stop/status',lambda m:add('guard',json.loads(m.data)),10),
    node.create_subscription(Twist,'/cmd_vel_safe',lambda m:add('safe',[m.linear.x,m.angular.z]),10),
    node.create_subscription(LaserScan,'/scan',lambda m:add('scan',(m.header.stamp.sec,m.header.stamp.nanosec,list(m.ranges))),qos_profile_sensor_data),
    node.create_subscription(PoseWithCovarianceStamped,'/pose',lambda m:add('pose',[m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w]),10),
    node.create_subscription(Odometry,'/odom',lambda m:add('odom',[m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w,m.pose.covariance[0]]),10)]
try:
    begin=time.monotonic()
    while time.monotonic()-begin<7:rclpy.spin_once(node,timeout_sec=.05)
    now=time.monotonic()
    for key in ('diag','guard','safe','scan'):
        assert rows[key] and now-rows[key][-1][0]<.5,(key,'missing/stale')
    assert node.count_publishers('/cmd_vel')==0,'active motion publisher'
    assert all(len(v)>=12 and all(math.isfinite(v[i]) and v[i]==0. for i in (3,4,6,7,8,9)) for t,v in rows['diag'])
    assert all(v==[0.,0.] for t,v in rows['safe'])
    with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=2) as response:nav=json.load(response)
    assert nav['active'] is False
    a=rows['scan'][0][1][2];diff=[]
    for t,(_,__,b) in rows['scan'][1:]:
        values=sorted(abs(x-y) for x,y in zip(a,b) if math.isfinite(x) and math.isfinite(y) and x>0 and y>0)
        assert len(values)>100
        diff.append(values[len(values)//2])
    assert max(diff)<.02,('scan_changed',max(diff))
    result={'counts':{k:len(v) for k,v in rows.items()},'max_scan_median_difference_m':max(diff),
        'raw_publishers':node.count_publishers('/cmd_vel'),'encoder_subscribers_excluding_probe':node.count_subscribers('/encoder')-1,
        'last_diag':rows['diag'][-1][1],'last_encoder':rows['encoder'][-1][1] if rows['encoder'] else None,
        'last_vel':rows['vel'][-1][1] if rows['vel'] else None,'last_guard':rows['guard'][-1][1],
        'odom_endpoints':[rows['odom'][i][1] for i in (0,-1)] if rows['odom'] else [],'nav':nav,'motion_requested':False}
    if '--after' in sys.argv:
        assert all(len(v)==13 and v[12]==0. for t,v in rows['diag'])
        assert result['encoder_subscribers_excluding_probe']==0
        assert all(v==[0,0] for t,v in rows['encoder'])
        assert all(v==[None,None] for t,v in rows['vel'])
        assert rows['odom'] and result['odom_endpoints'][0]==result['odom_endpoints'][1]
        assert rows['guard'][-1][1]['encoder_enabled'] is False
        assert rows['guard'][-1][1]['policy_version']==11
        assert rows['guard'][-1][1]['obstacle_stop_enabled'] is True
        assert nav['motion_settings_match'] is True
        assert nav['motion_settings_id']==rows['guard'][-1][1]['motion_settings_id']
    suffix='after' if '--after' in sys.argv else 'before'
    (ROOT/'updates/motion-settings-20261027'/('stationary-'+suffix+'.json')).write_text(json.dumps(result,indent=2))
    print(json.dumps(result))
finally:node.destroy_node();rclpy.shutdown()
