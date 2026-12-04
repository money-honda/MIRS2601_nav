"""Actual guard/navigation on domain 119 only; no hardware or goal starts."""
import copy,json,math,os
from pathlib import Path
import sys,time

for key in ('FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):
    os.environ.pop(key,None)
os.environ.update(ROS_DOMAIN_ID='119',ROS_LOCALHOST_ONLY='1',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                  RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'candidate/tools'))
import rclpy
rclpy.init(domain_id=119)
assert rclpy.get_default_context().get_domain_id()==119, 'Isolation must be verified before creating publishers'
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy,ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist,TransformStamped,PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Float64MultiArray,String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster
import front_obstacle_stop as guard_module
from front_obstacle_stop import FrontStop
from pin_navigation import PinNavigation
from self_filter_model import active_model

EXAMPLE=json.loads((ROOT/'candidate/evidence/paired-examples.json').read_text())[0]
MODEL=active_model()
results={'domain':119,'hardware_connected':False,'goal_started':False,'checks':[]}

class Fixture(Node):
    def __init__(self):
        super().__init__('isolated_scan_fixture')
        assert self.context.get_domain_id()==119
        self.raw=self.create_publisher(LaserScan,'/scan_raw',qos_profile_sensor_data)
        self.filtered=self.create_publisher(LaserScan,'/scan',qos_profile_sensor_data)
        self.cmd=self.create_publisher(Twist,'/cmd_vel',10)
        self.diag=self.create_publisher(Float64MultiArray,'/rc_debug',10)
        self.pose=self.create_publisher(PoseWithCovarianceStamped,'/pose',10)
        q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.map=self.create_publisher(OccupancyGrid,'/map_dynamic',q)
        self.tf=TransformBroadcaster(self);self.static=StaticTransformBroadcaster(self)
        self.create_subscription(Twist,'/cmd_vel_safe',self.safe,10)
        self.create_subscription(String,'/front_stop/status',self.status,10)
        self.v=0.;self.raw_enabled=True;self.scans_enabled=True;self.mutate=False;self.wedge=False;self.near=False
        self.latest=None;self.outputs=[]
        t=TransformStamped();t.header.frame_id='base_link';t.child_frame_id=MODEL.frame_id
        t.transform.translation.x,t.transform.translation.y=MODEL.laser[:2]
        t.transform.rotation.z=math.sin(MODEL.laser[2]/2);t.transform.rotation.w=math.cos(MODEL.laser[2]/2)
        self.static.sendTransform(t)
        self.emit_map();self.create_timer(.1,self.emit)
    def safe(self,msg):self.outputs.append((time.monotonic(),msg.linear.x,msg.angular.z))
    def status(self,msg):self.latest=json.loads(msg.data)
    def emit_map(self):
        m=OccupancyGrid();m.header.frame_id='map';m.info.resolution=.05;m.info.width=m.info.height=160
        m.info.origin.position.x=m.info.origin.position.y=-4.;m.info.origin.orientation.w=1.
        m.data=[0]*(160*160);self.map.publish(m)
    def emit(self):
        stamp=self.get_clock().now().to_msg()
        t=TransformStamped();t.header.stamp=stamp;t.header.frame_id='map';t.child_frame_id='base_link';t.transform.rotation.w=1.
        self.tf.sendTransform(t)
        p=PoseWithCovarianceStamped();p.header.stamp=stamp;p.header.frame_id='map';p.pose.pose.orientation.w=1.;self.pose.publish(p)
        d=Float64MultiArray();d.data=[0.]*13;d.data[5]=d.data[10]=d.data[11]=1.;self.diag.publish(d)
        c=Twist();c.linear.x=self.v;self.cmd.publish(c)
        if not self.scans_enabled:return
        raw=LaserScan();raw.header.stamp=stamp;raw.header.frame_id=MODEL.frame_id
        raw.angle_min=EXAMPLE['angle_min'];raw.angle_increment=EXAMPLE['increment']
        raw.angle_max=raw.angle_min+raw.angle_increment*1079
        raw.range_min=EXAMPLE['range_min'];raw.range_max=EXAMPLE['range_max'];raw.scan_time=.1;raw.time_increment=.1/1080
        ranges=list(EXAMPLE['raw_ranges'])
        if self.wedge:ranges[:200]=[math.nan]*200
        if self.near:ranges[0]=.4
        raw.ranges=ranges
        f=copy.deepcopy(raw)
        f.ranges=MODEL.filter(raw.ranges,raw.angle_min,raw.angle_increment,raw.range_min,raw.range_max)[0]
        if self.mutate:f.ranges[0]=math.nan
        # Deliberately deliver filtered first; bounded pairing must tolerate arrival ordering.
        self.filtered.publish(f)
        if self.raw_enabled:self.raw.publish(raw)

fixture=Fixture();guard=FrontStop();nav=PinNavigation();executor=SingleThreadedExecutor()
for node in (fixture,guard,nav):executor.add_node(node)

def spin(seconds):
    end=time.monotonic()+seconds
    while time.monotonic()<end:executor.spin_once(timeout_sec=.01)
def check(name,condition):
    assert condition,name+' '+str(fixture.latest)
    results['checks'].append(name)
def tail_nonzero():
    recent=[(v,w) for t,v,w in fixture.outputs if t>time.monotonic()-.2]
    return bool(recent) and any(abs(v)>1e-6 or abs(w)>1e-6 for v,w in recent)
def reset():
    fixture.v=0.;fixture.raw_enabled=True;fixture.scans_enabled=True;fixture.mutate=False;fixture.wedge=False;fixture.near=False
    spin(.8)
    response=guard.reset(Trigger.Request(),Trigger.Response())
    assert response.success,response.message
    spin(.3)
    assert not tail_nonzero()

try:
    spin(2.5)
    check('exact_raw_pair_healthy_with_real_filtered_failure',guard.healthy and not guard.live.filtered_healthy and guard.live.health_source=='verified_raw')
    # Refill free map so this verifies scan readiness rather than map expiry.
    fixture.emit_map();spin(.2)
    nav.ready()
    check('navigation_accepts_verified_raw_with_same_stamp_transforms',nav.live.healthy and not nav.live.filtered_healthy)
    fixture.v=.05;spin(.5)
    check('synthetic_command_allowed_when_obstacle_stop_off',tail_nonzero())
    fixture.raw_enabled=False;spin(1.)
    check('missing_matching_raw_stops_and_latches',not tail_nonzero() and guard.gate.latched)
    fixture.raw_enabled=True;fixture.v=0.;spin(.8)
    check('raw_recovery_does_not_clear_latch',guard.gate.latched and not tail_nonzero())
    reset();check('manual_release_at_rest_stays_zero',not guard.gate.latched and not tail_nonzero())
    fixture.v=.05;fixture.mutate=True;spin(.4)
    check('unexpected_filtered_change_stops_and_latches',not tail_nonzero() and guard.gate.latched)
    reset();fixture.v=.05;fixture.wedge=True;spin(.4)
    check('genuine_missing_wedge_stops_with_obstacle_stop_off',not guard.healthy and not tail_nonzero() and guard.gate.latched)
    reset();fixture.v=.05;spin(.3)
    fixture.scans_enabled=False;spin(.9)
    check('scan_watchdog_stops_and_latches',not tail_nonzero() and guard.gate.latched)
    reset();guard_module.OBSTACLE_STOP_ENABLED=True;fixture.v=.05;fixture.near=True;spin(.4)
    check('obstacle_stop_on_still_rejects_near_object',guard.healthy and not tail_nonzero() and fixture.latest['motion_reason'] in ('near_obstacle','body_obstacle','swept_obstacle'))
    guard_module.OBSTACLE_STOP_ENABLED=False;reset()
    check('no_navigation_goal_or_publisher_created',nav.publisher is None and not nav.active())
    results['success']=True
finally:
    fixture.v=0.
    spin(.3)
    results['final_zero']=not tail_nonzero()
    (ROOT/'ros-test-results.json').write_text(json.dumps(results,ensure_ascii=False,indent=2))
    for node in (nav,guard,fixture):node.destroy_node()
    executor.shutdown();rclpy.shutdown()
print(json.dumps(results,ensure_ascii=False,indent=2))
