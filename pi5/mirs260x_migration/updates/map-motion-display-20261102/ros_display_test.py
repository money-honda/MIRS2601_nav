"""Exercise the actual HTTP exporter against synthetic moving scans, domain 119.

No command topics, navigation endpoints, or production map files are used.
"""
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
import urllib.request

assert os.environ.get('ROS_DOMAIN_ID') == '119'
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
ROOT = Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT))
from test_display_projection import compose, trajectory, ray_distance, EXT, wall_error
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy


def tf(parent,child,p,stamp):
    m=TransformStamped();m.header.frame_id=parent;m.child_frame_id=child;m.header.stamp=stamp
    m.transform.translation.x=p['x'];m.transform.translation.y=p['y']
    m.transform.rotation.z=math.sin(p['a']/2);m.transform.rotation.w=math.cos(p['a']/2)
    return m


code="""import sys
sys.path.insert(0,sys.argv[1])
sys.path.insert(1,sys.argv[2])
import live_map_http as app
server=app.ThreadingHTTPServer
app.ThreadingHTTPServer=lambda address,handler:server(('127.0.0.1',18768),handler)
app.main()
"""
log=(ROOT/'ros-exporter-test.log').open('w')
child=subprocess.Popen([sys.executable,'-c',code,str(ROOT/'candidate/tools'),str(ROOT/'current/tools')],stdout=log,stderr=subprocess.STDOUT)
rclpy.init();node=rclpy.create_node('overlay_synthetic_fixture')
scan_pub=node.create_publisher(LaserScan,'/scan',qos_profile_sensor_data)
latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
map_pub=node.create_publisher(OccupancyGrid,'/map_dynamic',latched)
broadcaster=TransformBroadcaster(node);static=StaticTransformBroadcaster(node)
static.sendTransform(tf('base_link','laser',EXT,node.get_clock().now().to_msg()))
m=OccupancyGrid();m.header.frame_id='map';m.info.width=m.info.height=2;m.info.resolution=.05
m.info.origin.orientation.w=1.;m.data=[0,0,0,100];map_pub.publish(m)
start_ns=node.get_clock().now().nanoseconds
observations=[];old_errors=[];end=time.monotonic()+7
last_scan=last_fetch=0.
try:
    while time.monotonic()<end:
        now=node.get_clock().now();ns=now.nanoseconds;t=(ns-start_ns)*1e-9
        broadcaster.sendTransform([tf('odom','base_link',trajectory(t),now.to_msg()),
            tf('map','odom',{'x':0.,'y':0.,'a':0.},rclpy.time.Time(nanoseconds=ns+200000000).to_msg())])
        rclpy.spin_once(node,timeout_sec=.001)
        mono=time.monotonic()
        if mono-last_scan>.1 and t>.5:
            scan=LaserScan();scan.header.frame_id='laser'
            scan.header.stamp=rclpy.time.Time(nanoseconds=ns-100000000).to_msg()
            scan.angle_min=-math.pi;scan.angle_max=math.pi;scan.angle_increment=2*math.pi/1079
            scan.time_increment=.1/1079;scan.scan_time=.1;scan.range_min=.05;scan.range_max=40.
            ranges=[]
            for i in range(1080):
                at=t-.1+.1*(1079-i)/1079
                p=compose(trajectory(at),EXT)
                ranges.append(ray_distance(p,p['a']+scan.angle_min+i*scan.angle_increment))
            scan.ranges=ranges;scan_pub.publish(scan);last_scan=mono
        if mono-last_fetch>.2 and t>1.:
            try:
                with urllib.request.urlopen('http://127.0.0.1:18768/state',timeout=.4) as r:d=json.load(r)
                p=d.get('scan_in_map')
                if p and (not observations or p['header']['stamp']!=observations[-1]['stamp']):
                    observations.append({'stamp':p['header']['stamp'],'method':p['method'],
                        'wall_error_m':wall_error(p['points']),
                        'age_s':d['server_time']-p['header']['stamp']['sec']-p['header']['stamp']['nanosec']*1e-9})
            except (OSError,ValueError):pass
            last_fetch=mono
        if child.poll() is not None:raise RuntimeError('Exporter exited')
        time.sleep(.018)
    assert len(observations)>=10,observations
    assert all(x['method']=='tf_motion_compensated' for x in observations),observations
    assert max(x['wall_error_m'] for x in observations)<.003,observations
    assert max(x['age_s'] for x in observations)<.5,observations
    # A raw velocity command publisher/subscriber is never created by this test.
    assert node.count_publishers('/cmd_vel')==node.count_subscribers('/cmd_vel')==0
    result={'passed':True,'domain':119,'localhost_only':True,'observations':len(observations),
        'max_mean_wall_error_m':max(x['wall_error_m'] for x in observations),
        'max_acquisition_age_s':max(x['age_s'] for x in observations),
        'cmd_vel_publishers':0,'cmd_vel_subscribers':0}
    (ROOT/'ros-test-result.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result))
finally:
    child.terminate()
    try:child.wait(timeout=4)
    except subprocess.TimeoutExpired:child.kill();child.wait()
    log.close();node.destroy_node();rclpy.shutdown()
