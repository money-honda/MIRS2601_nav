"""Real controllers, synthetic sensors, verified localhost ROS domain 119 only."""
import argparse,copy,json,math,os,sys,time
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('case',choices=['left','right','stale_pose','scan_loss','heartbeat_loss','pose_shift','no_motion','obstacle','disabled','delayed_pose']);args=p.parse_args()
for k in ('FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):os.environ.pop(k,None)
os.environ.update(ROS_DOMAIN_ID='119',ROS_LOCALHOST_ONLY='1',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,'/home/mirs2601/mirs260x_migration/tools');sys.path.insert(0,str(ROOT/'candidate/tools'))
from test_goal_limits import load_mode
policy,_=load_mode(args.case=='obstacle',False)
import rclpy
rclpy.init(domain_id=119)
assert rclpy.get_default_context().get_domain_id()==119,'Verify isolation before any publisher exists'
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
import pin_navigation as nav_module
from self_filter_model import active_model
from turn_settings import SETTINGS as TURN_TIMING
if args.case=='disabled':nav_module.TURN_SETTINGS=dict(nav_module.TURN_SETTINGS,enabled=False)
MODEL=active_model();nav=None
results={'case':args.case,'domain':119,'hardware_connected':False,'real_robot_goal_started':False,'checks':[]}

class Fixture(Node):
    def __init__(self):
        super().__init__('isolated_staged_turn_fixture');assert self.context.get_domain_id()==119
        self.raw=self.create_publisher(LaserScan,'/scan_raw',qos_profile_sensor_data)
        self.filtered=self.create_publisher(LaserScan,'/scan',qos_profile_sensor_data)
        self.diag=self.create_publisher(Float64MultiArray,'/rc_debug',10)
        self.pose=self.create_publisher(PoseWithCovarianceStamped,'/pose',10)
        q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.map=self.create_publisher(OccupancyGrid,'/map_dynamic',q)
        self.tf=TransformBroadcaster(self);self.static=StaticTransformBroadcaster(self)
        self.outputs=[];self.applied_w=0.;self.truth_a=0.;self.last_emit=time.monotonic()
        self.coarse_at=None;self.phase_seen=set();self.max_slam_age=0.;self.old_stamp=None
        self.near=False;self.near_cleared=False;self.drop_scans=False;self.done_seen=False;self.premature_forward=False
        self.create_subscription(Twist,'/cmd_vel_safe',self.on_safe,10)
        t=TransformStamped();t.header.frame_id='base_link';t.child_frame_id=MODEL.frame_id
        t.transform.translation.x,t.transform.translation.y=MODEL.laser[:2]
        t.transform.rotation.z=math.sin(MODEL.laser[2]/2);t.transform.rotation.w=math.cos(MODEL.laser[2]/2)
        self.static.sendTransform(t);self.emit_map();self.create_timer(.1,self.emit);self.create_timer(1.,self.emit_map)
    def on_safe(self,m):
        self.applied_w=m.angular.z
        self.outputs.append((time.monotonic(),m.linear.x,m.angular.z,nav.turn.phase if nav else 'startup'))
        if m.linear.x>1e-6 and args.case!='disabled' and not self.done_seen:self.premature_forward=True
    def emit_map(self):
        m=OccupancyGrid();m.header.frame_id='map';m.info.resolution=.05;m.info.width=m.info.height=160
        m.info.origin.position.x=m.info.origin.position.y=-4.;m.info.origin.orientation.w=1.;m.data=[0]*(160*160)
        self.map.publish(m)
    def emit(self):
        now=time.monotonic();dt=min(.2,now-self.last_emit);self.last_emit=now
        if args.case!='no_motion':self.truth_a=math.atan2(math.sin(self.truth_a+self.applied_w*dt*math.radians(TURN_TIMING["coarse_estimated_deg_s"])/policy.MAX_ANGULAR_SPEED),math.cos(self.truth_a+self.applied_w*dt*math.radians(TURN_TIMING["coarse_estimated_deg_s"])/policy.MAX_ANGULAR_SPEED))
        phase=nav.turn.phase if nav else 'idle';self.phase_seen.add(phase)
        if phase=='done':self.done_seen=True
        if phase=='coarse' and self.coarse_at is None:self.coarse_at=now
        if nav and phase=='coarse' and nav.slam_pose_stamp is not None:
            s=nav.slam_pose_stamp;self.max_slam_age=max(self.max_slam_age,time.time()-s.sec-s.nanosec*1e-9)
        elapsed=now-self.coarse_at if self.coarse_at is not None else 0.
        if args.case=='scan_loss' and self.coarse_at and elapsed>.5:self.drop_scans=True
        if args.case=='obstacle' and self.coarse_at and elapsed>.5 and not self.near_cleared:self.near=True
        stamp=self.get_clock().now().to_msg()
        frozen=phase=='coarse' and args.case in ('left','right')
        stale=args.case=='stale_pose' and self.coarse_at is not None
        shift=.3 if args.case=='pose_shift' and phase=='settling' else 0.
        if not frozen:
            t=TransformStamped();t.header.stamp=stamp;t.header.frame_id='map';t.child_frame_id='base_link'
            a=0. if stale else self.truth_a;t.transform.translation.x=shift
            t.transform.rotation.z=math.sin(a/2);t.transform.rotation.w=math.cos(a/2);self.tf.sendTransform(t)
            p=PoseWithCovarianceStamped();p.header.frame_id='map';p.header.stamp=self.old_stamp if stale else (rclpy.time.Time(nanoseconds=self.get_clock().now().nanoseconds-1200000000).to_msg() if args.case=='delayed_pose' else stamp)
            p.pose.pose.position.x=shift;p.pose.pose.orientation.z=math.sin(a/2);p.pose.pose.orientation.w=math.cos(a/2)
            self.pose.publish(p)
            if not stale:self.old_stamp=stamp
        d=Float64MultiArray();d.data=[0.]*13;d.data[5]=d.data[10]=d.data[11]=1.;self.diag.publish(d)
        if self.drop_scans:return
        raw=LaserScan();raw.header.stamp=stamp;raw.header.frame_id=MODEL.frame_id
        raw.angle_min=-math.pi;raw.angle_increment=2*math.pi/1080;raw.angle_max=raw.angle_min+raw.angle_increment*1079
        raw.range_min=.05;raw.range_max=40.;raw.scan_time=.1;raw.time_increment=.1/1080;raw.ranges=[35.]*1080
        if self.near:raw.ranges[0]=.4
        f=copy.deepcopy(raw);f.ranges=MODEL.filter(raw.ranges,raw.angle_min,raw.angle_increment,raw.range_min,raw.range_max)[0]
        self.filtered.publish(f);self.raw.publish(raw)

fixture=Fixture();guard=FrontStop();nav=PinNavigation();executor=SingleThreadedExecutor()
for n in (fixture,guard,nav):executor.add_node(n)
def spin(seconds,heartbeat=True):
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        if heartbeat and nav.active():nav.dispatch('heartbeat',{'run_id':nav.run_id,'lease':nav.lease,'seq':nav.seq+1})
        executor.spin_once(timeout_sec=.01)
def check(name,condition):
    assert condition,name+' '+nav.state+' '+nav.message
    results['checks'].append(name)
try:
    spin(3.);nav.ready()
    goal=(-1.,0.) if args.case=='left' else (0.,-1.) if args.case=='right' else (0.,1.)
    plan=nav.dispatch('preview',{'x':goal[0],'y':goal[1]});nav.dispatch('start',{'plan_id':plan['plan_id']})
    began=time.monotonic();obstacle_verified=False
    while time.monotonic()-began<24.:
        heartbeat=not(args.case=='heartbeat_loss' and fixture.coarse_at and time.monotonic()-fixture.coarse_at>.2)
        spin(.05,heartbeat)
        if args.case=='obstacle' and fixture.near and time.monotonic()-fixture.coarse_at>1.7:
            recent=[(v,w) for t,v,w,phase in fixture.outputs if t>time.monotonic()-.3]
            check('near_obstacle_stops_pure_turn',bool(recent) and all(v==w==0. for v,w in recent))
            obstacle_verified=True;fixture.near=False;fixture.near_cleared=True
        if nav.state=='error':break
        if any(v>1e-6 for _,v,_,_ in fixture.outputs):break
    normal=args.case in ('left','right','obstacle','disabled','delayed_pose')
    if normal:
        check('turn_completes_then_forward_is_allowed',any(v>1e-6 for _,v,_,_ in fixture.outputs))
        if args.case=='disabled':check('switch_restores_previous_controller','coarse' not in fixture.phase_seen and 'fine' not in fixture.phase_seen)
        else:
            check('no_forward_before_post_stop_lidar_confirmation',not fixture.premature_forward and fixture.done_seen)
            check('coarse_stop_and_fine_phases_seen',{'coarse','settling','fine','done'}<=fixture.phase_seen)
            check('final_heading_within_fine_tolerance',abs(math.atan2(math.sin(math.atan2(goal[1],goal[0])-fixture.truth_a),math.cos(math.atan2(goal[1],goal[0])-fixture.truth_a)))<=math.radians(4.))
        if args.case in ('left','right'):check('coarse_does_not_require_live_map_alignment',fixture.max_slam_age>.5)
        if args.case=='obstacle':check('obstacle_test_ran',obstacle_verified)
    else:
        check('fault_stops_instead_of_forward_motion',nav.state=='error' and not any(v>1e-6 for _,v,_,_ in fixture.outputs))
        expected={'stale_pose':'LiDAR姿勢','scan_loss':'LiDAR','heartbeat_loss':'接続','pose_shift':'位置が大きく','no_motion':'向きの変化'}[args.case]
        check('specific_fault_reported',expected in nav.message or args.case=='scan_loss' and ('スキャン' in nav.message or '異常停止' in nav.message))
    nav.dispatch('stop',{});spin(1.)
    if args.case=='scan_loss':
        fixture.drop_scans=False;args.case='scan_loss_recovered';spin(.8)
        check('restoring_scan_does_not_release_existing_latch',guard.gate.latched)
    check('final_output_zero',bool(fixture.outputs) and all(v==w==0. for _,v,w,_ in fixture.outputs[-5:]))
    check('publisher_destroyed_at_rest',fixture.count_publishers('/cmd_vel')==0)
    check('speed_limits_preserved',all(abs(v)<=policy.MAX_LINEAR_SPEED+1e-6 and abs(w)<=policy.MAX_ANGULAR_SPEED+1e-6 for _,v,w,_ in fixture.outputs))
    results.update(success=True,phases=sorted(fixture.phase_seen),maximum_slam_age_during_coarse_s=fixture.max_slam_age,
                   coarse_count=nav.turn.coarse_count,fine_count=nav.turn.fine_count)
finally:
    results['final_zero']=bool(fixture.outputs) and all(v==w==0. for _,v,w,_ in fixture.outputs[-5:])
    (ROOT/('ros-turn-'+results['case']+'.json')).write_text(json.dumps(results,ensure_ascii=False,indent=2))
    for n in (nav,guard,fixture):n.destroy_node()
    executor.shutdown();rclpy.shutdown()
print(json.dumps(results,ensure_ascii=False,indent=2))
