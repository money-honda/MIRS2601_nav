"""Read-only capture. Creates subscriptions only; never publishes commands."""
import sys,json,time,math,collections
sys.path.insert(0,'/home/mirs2601/mirs260x_migration/tools')
import rclpy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import String,Float64MultiArray
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer,TransformListener,TransformException
from scan_projection import planar_pose
from front_obstacle_logic import scan_healthy,scan_points
from live_scan_safety import LiveScan
from robot_geometry import motion_clear
from pin_nav_core import Grid
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict

rclpy.init();node=rclpy.create_node('read_only_nav_diagnosis')
buffer=Buffer();listener=TransformListener(buffer,node)
guards=[];diags=[];requests=[];outputs=[];latest=None;checks=[];checked_at=0.;grid=None;grid_at=0.
def map_callback(msg):
    global grid,grid_at
    if time.monotonic()-grid_at<.5:return
    grid=Grid(message_to_ordereddict(msg.info),msg.data);grid_at=time.monotonic()
qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
node.create_subscription(OccupancyGrid,'/map_dynamic',map_callback,qos)
def map_evidence(msg):
    if grid is None or time.monotonic()-grid_at>3:return None
    p=planar_pose(buffer.lookup_transform('map','base_link',rclpy.time.Time.from_msg(msg.header.stamp)).transform)
    c,s=math.cos(p['a']),math.sin(p['a'])
    return lambda x,y:grid.observed_free((p['x']+c*x-s*y,p['y']+s*x+c*y))
node.create_subscription(String,'/front_stop/status',lambda msg:guards.append(json.loads(msg.data)),20)
node.create_subscription(Float64MultiArray,'/rc_debug',lambda msg:diags.append(list(msg.data)),20)
node.create_subscription(Twist,'/cmd_vel',lambda msg:requests.append([msg.linear.x,msg.angular.z]),20)
node.create_subscription(Twist,'/cmd_vel_safe',lambda msg:outputs.append([msg.linear.x,msg.angular.z]),20)
def scan(msg):
    global latest,checked_at
    latest=msg
    if time.monotonic()-checked_at<.2:return
    try:
        tf=buffer.lookup_transform('base_link',msg.header.frame_id,rclpy.time.Time.from_msg(msg.header.stamp))
        live=LiveScan(msg.ranges,msg.angle_min,msg.angle_increment,msg.range_min,msg.range_max,planar_pose(tf.transform))
        known=map_evidence(msg)
        checks.append({name:live.allows(v,w,known_free=known)[0] for name,v,w in [('forward',.1,0.),('left',0.,.2),('right',0.,-.2)]})
        checked_at=time.monotonic()
    except TransformException:pass
node.create_subscription(LaserScan,'/scan',scan,qos_profile_sensor_data)
end=time.monotonic()+8
while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
result={'guard_samples':len(guards),'guard_reasons':dict(collections.Counter('|'.join((v['reason'],v['scan_reason'],v.get('motion_reason',''))) for v in guards)),
        'last_guard':guards[-1] if guards else None,'diagnostic_samples':len(diags),'last_diagnostic':diags[-1] if diags else None,
        'request_samples':len(requests),'last_requests':requests[-5:],'safe_samples':len(outputs),'last_safe':outputs[-5:],
        'raw_publishers':node.count_publishers('/cmd_vel'),'safe_publishers':node.count_publishers('/cmd_vel_safe'),
        'motion_check_history':{'samples':len(checks),'allowed':{name:sum(v[name] for v in checks) for name in ('forward','left','right')}}}
if latest:
    scan=latest;result['scan']={'count':len(scan.ranges),'angle_min':scan.angle_min,'increment':scan.angle_increment,'range_min':scan.range_min,'range_max':scan.range_max,
                            'finite':sum(math.isfinite(d) and scan.range_min<=d<=scan.range_max for d in scan.ranges)}
    try:
        tf=buffer.lookup_transform('base_link',scan.header.frame_id,rclpy.time.Time.from_msg(scan.header.stamp));p=planar_pose(tf.transform)
        live=LiveScan(scan.ranges,scan.angle_min,scan.angle_increment,scan.range_min,scan.range_max,p)
        result['laser_in_body']=p;result['healthy']=live.healthy
        result['scan_data']={'ranges':[float(d) if math.isfinite(d) else None for d in scan.ranges],
                             'angle_min':scan.angle_min,'increment':scan.angle_increment,'range_min':scan.range_min,'range_max':scan.range_max,'laser_in_body':p}
        gaps=[];run=0
        for d in scan.ranges:
            if not math.isfinite(d) or not scan.range_min<=d<=scan.range_max:run+=1
            elif run:gaps.append(run);run=0
        if run:gaps.append(run)
        result['gap_beams']=sorted(gaps,reverse=True)
        result['motion_checks']={name:{'geometry':motion_clear(live.points,v,w),'observed':live.allows(v,w)} for name,v,w in [('forward',.1,0.),('left',0.,.2),('right',0.,-.2)]}
        known=map_evidence(scan)
        result['mapped_motion_checks']={name:live.allows(v,w,known_free=known) for name,v,w in [('forward',.1,0.),('left',0.,.2),('right',0.,-.2)]}
        result['nearest_returns']=sorted(live.points,key=lambda q:math.hypot(*q))[:20]
        sectors=[]
        for k in range(4):
            entries=[]
            for i,d in enumerate(scan.ranges):
                a=(p['a']+scan.angle_min+i*scan.angle_increment)%(2*math.pi)
                if int((a+math.pi/4)%(2*math.pi)/(math.pi/2))==k:entries.append(d)
            sectors.append({'sector':k,'total':len(entries),'valid':sum(math.isfinite(d) and scan.range_min<=d<=scan.range_max for d in entries)})
        result['sectors']=sectors
    except TransformException as error:result['transform_error']=str(error)
print(json.dumps(result,allow_nan=False))
node.destroy_node();rclpy.shutdown()
