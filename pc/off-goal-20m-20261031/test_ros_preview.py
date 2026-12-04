"""Preview only, actual ROS classes on verified localhost domain 119."""
import argparse,copy,json,math,os,sys,time
from pathlib import Path

parser=argparse.ArgumentParser();parser.add_argument('--stop',choices=('on','off'),required=True)
parser.add_argument('--encoders',choices=('on','off'),required=True);args=parser.parse_args()
for key in ('FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):os.environ.pop(key,None)
os.environ.update(ROS_DOMAIN_ID='119',ROS_LOCALHOST_ONLY='1',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                  RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(Path('/home/mirs2601/mirs260x_migration/tools')))
sys.path.insert(0,str(ROOT/'candidate/tools'))
from test_goal_limits import load_mode
policy,_=load_mode(args.stop=='on',args.encoders=='on')
import rclpy
rclpy.init(domain_id=119)
assert rclpy.get_default_context().get_domain_id()==119,'Isolation must be verified before publishers'
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy,ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist,TransformStamped,PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Float64MultiArray
from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster
from front_obstacle_stop import FrontStop
from pin_navigation import PinNavigation
from self_filter_model import active_model

MODEL=active_model()
results={'domain':119,'stop':args.stop,'encoders':args.encoders,'goal_started':False,'checks':[]}

class Fixture(Node):
    def __init__(self):
        super().__init__('isolated_goal_preview_fixture')
        assert self.context.get_domain_id()==119
        self.raw=self.create_publisher(LaserScan,'/scan_raw',qos_profile_sensor_data)
        self.filtered=self.create_publisher(LaserScan,'/scan',qos_profile_sensor_data)
        self.diag=self.create_publisher(Float64MultiArray,'/rc_debug',10)
        self.pose=self.create_publisher(PoseWithCovarianceStamped,'/pose',10)
        q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.map=self.create_publisher(OccupancyGrid,'/map_dynamic',q)
        self.tf=TransformBroadcaster(self);self.static=StaticTransformBroadcaster(self)
        self.outputs=[]
        self.create_subscription(Twist,'/cmd_vel_safe',lambda m:self.outputs.append((m.linear.x,m.angular.z)),10)
        t=TransformStamped();t.header.frame_id='base_link';t.child_frame_id=MODEL.frame_id
        t.transform.translation.x,t.transform.translation.y=MODEL.laser[:2]
        t.transform.rotation.z=math.sin(MODEL.laser[2]/2);t.transform.rotation.w=math.cos(MODEL.laser[2]/2)
        self.static.sendTransform(t)
        self.create_timer(.1,self.emit);self.create_timer(1.,self.emit_map);self.emit_map()
    def emit_map(self):
        m=OccupancyGrid();m.header.frame_id='map';m.info.resolution=.05;m.info.width=m.info.height=160
        m.info.origin.position.x=m.info.origin.position.y=-4.;m.info.origin.orientation.w=1.
        m.data=[0]*(160*160);self.map.publish(m)
    def emit(self):
        stamp=self.get_clock().now().to_msg()
        t=TransformStamped();t.header.stamp=stamp;t.header.frame_id='map';t.child_frame_id='base_link';t.transform.rotation.w=1.
        self.tf.sendTransform(t)
        p=PoseWithCovarianceStamped();p.header.stamp=stamp;p.header.frame_id='map';p.pose.pose.orientation.w=1.;self.pose.publish(p)
        d=Float64MultiArray();d.data=[0.]*13;d.data[5]=d.data[10]=d.data[11]=1.
        d.data[12]=1. if args.encoders=='on' else 0.;self.diag.publish(d)
        raw=LaserScan();raw.header.stamp=stamp;raw.header.frame_id=MODEL.frame_id
        raw.angle_min=-math.pi;raw.angle_increment=2*math.pi/1080;raw.angle_max=raw.angle_min+raw.angle_increment*1079
        # Synthetic distant hits leave the entire 25 m ON-mode route clear.
        raw.range_min=.05;raw.range_max=40.;raw.scan_time=.1;raw.time_increment=.1/1080
        raw.ranges=[35.]*1080
        f=copy.deepcopy(raw)
        f.ranges=MODEL.filter(raw.ranges,raw.angle_min,raw.angle_increment,raw.range_min,raw.range_max)[0]
        self.filtered.publish(f);self.raw.publish(raw)

fixture=Fixture();guard=FrontStop();nav=PinNavigation();executor=SingleThreadedExecutor()
for node in (fixture,guard,nav):executor.add_node(node)
def spin(seconds):
    end=time.monotonic()+seconds
    while time.monotonic()<end:executor.spin_once(timeout_sec=.01)
def check(name,condition):
    assert condition,name
    results['checks'].append(name)
try:
    spin(3.)
    nav.ready()
    check('fresh_scan_and_matching_policy_ready',guard.healthy and nav.live.healthy and not guard.gate.latched)
    limit=policy.MAX_GOAL_DISTANCE
    for x,y in ((limit,0.),(-limit,0.),(.6*limit,.8*limit)):
        preview=nav.dispatch('preview',{'x':x,'y':y})
        check('boundary_preview_'+str((x,y)),preview['ok'] and preview['path'][-1]==[x,y])
        check('preview_has_no_motion_publisher_'+str((x,y)),nav.publisher is None and fixture.count_publishers('/cmd_vel')==0)
        spin(.15)
    try:nav.dispatch('preview',{'x':limit+.01,'y':0.})
    except ValueError as error:check('over_limit_rejected_with_actual_distance',f'{limit:g}m' in str(error))
    else:raise AssertionError('Over-limit goal accepted')
    spin(.3)
    check('status_reports_all_three_limits',all(nav.snapshot[k]==v for k,v in (
        ('max_goal_distance_m',limit),('max_path_length_m',policy.MAX_PATH_LENGTH),('max_goal_time_s',policy.MAX_GOAL_TIME))))
    check('map_extent_did_not_limit_off_goal',args.stop=='on' or max(abs(x) for x in nav.plan['goal'])>4.)
    check('no_commands_or_nonzero_outputs',bool(fixture.outputs) and all(v==w==0. for v,w in fixture.outputs) and fixture.count_publishers('/cmd_vel')==0)
    results.update(success=True,max_goal_distance_m=limit,max_path_length_m=policy.MAX_PATH_LENGTH,max_goal_time_s=policy.MAX_GOAL_TIME)
finally:
    results['final_zero']=bool(fixture.outputs) and all(v==w==0. for v,w in fixture.outputs)
    (ROOT/f'ros-preview-{args.stop}-{args.encoders}.json').write_text(json.dumps(results,ensure_ascii=False,indent=2))
    for node in (nav,guard,fixture):node.destroy_node()
    executor.shutdown();rclpy.shutdown()
print(json.dumps(results,ensure_ascii=False,indent=2))
