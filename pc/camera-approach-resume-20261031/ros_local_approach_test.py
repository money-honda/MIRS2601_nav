"""Local-camera controller and actual guard on localhost domain 119; no hardware."""
import copy,json,math,os,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parent
for key in ('FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):os.environ.pop(key,None)
os.environ.update(ROS_DOMAIN_ID='119',ROS_LOCALHOST_ONLY='1',RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
sys.path[:0]=[str(ROOT/'candidate/tools/camera_approach'),'/home/mirs2601/mirs260x_migration/tools']
import rclpy
rclpy.init(domain_id=119)
assert rclpy.get_default_context().get_domain_id()==119
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist,TransformStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String,Float64MultiArray
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster
from front_obstacle_stop import FrontStop
from self_filter_model import active_model
from camera_lidar_navigation import CameraLidarApproach
from person_approach.person_target import Configuration

MODEL=active_model();CONFIG=Configuration.load('/home/mirs2601/mirs260x_migration/tools/camera_approach/config.json')
report={'domain':119,'physical_robot_used':False,'map_or_odometry_published':False,'checks':[]}
class Fixture(Node):
    def __init__(self):
        super().__init__('isolated_local_camera_fixture');assert self.context.get_domain_id()==119
        self.raw=self.create_publisher(LaserScan,'/scan_raw',qos_profile_sensor_data)
        self.filtered=self.create_publisher(LaserScan,'/scan',qos_profile_sensor_data)
        self.target=self.create_publisher(String,'/person_target',1)
        self.diag=self.create_publisher(Float64MultiArray,'/rc_debug',10)
        self.create_subscription(Twist,'/cmd_vel_safe',self.safe,10)
        self.static=StaticTransformBroadcaster(self)
        t=TransformStamped();t.header.frame_id='base_link';t.child_frame_id=MODEL.frame_id
        t.transform.translation.x,t.transform.translation.y=MODEL.laser[:2]
        t.transform.rotation.z=math.sin(MODEL.laser[2]/2);t.transform.rotation.w=math.cos(MODEL.laser[2]/2);self.static.sendTransform(t)
        self.surface=1.52;self.visible=True;self.pid='P01';self.scan_enabled=True;self.raw_enabled=True;self.move=True;self.seq=0
        self.v=0.;self.outputs=[];self.previous=time.monotonic();self.create_timer(.1,self.emit)
    def safe(self,m):
        self.v=m.linear.x;self.outputs.append((time.monotonic(),m.linear.x,m.angular.z))
    def emit(self):
        now=time.monotonic();dt=min(.2,now-self.previous);self.previous=now
        if self.move:self.surface=max(.9,self.surface-self.v*dt)
        stamp=self.get_clock().now().to_msg();at=stamp.sec+stamp.nanosec*1e-9
        d=Float64MultiArray();d.data=[0.]*13;d.data[5]=d.data[10]=d.data[11]=1.;self.diag.publish(d)
        self.seq+=1;width=100*(1.52-.25)/(self.surface-.25)
        p={'version':1,'source':'synthetic-camera','seq':self.seq,'stamp':at,'identity_stamp':at,
           'detected':self.visible,'identity_confirmed':self.visible,'person_id':self.pid,
           'bbox':[640-width/2,250,width,120] if self.visible else None,
           'body_bbox_xyxy':[430,100,850,720] if self.visible else None,'head_yaw_deg':0.,'head_pitch_deg':0.,
           'image_width':1280,'image_height':720,'frame_id':'camera_front_optical'}
        m=String();m.data=json.dumps(p);self.target.publish(m)
        if not self.scan_enabled:return
        scan=LaserScan();scan.header.stamp=stamp;scan.header.frame_id=MODEL.frame_id
        scan.angle_min=-math.pi;scan.angle_increment=2*math.pi/1080;scan.angle_max=scan.angle_min+1079*scan.angle_increment
        scan.range_min=.05;scan.range_max=20.;scan.scan_time=.1;scan.time_increment=.1/1080
        ranges=[]
        for i in range(1080):
            angle=MODEL.laser[2]+scan.angle_min+i*scan.angle_increment
            angle=math.atan2(math.sin(angle),math.cos(angle))
            ranges.append((self.surface-MODEL.laser[0])/math.cos(angle) if abs(angle)<.13 else 5.)
        scan.ranges=ranges;filtered=copy.deepcopy(scan)
        filtered.ranges=MODEL.filter(scan.ranges,scan.angle_min,scan.angle_increment,scan.range_min,scan.range_max)[0]
        self.filtered.publish(filtered)
        if self.raw_enabled:self.raw.publish(scan)

fixture=Fixture();guard=FrontStop();executor=SingleThreadedExecutor();nodes=[fixture,guard]
for n in nodes:executor.add_node(n)
controller=None
def spin(seconds):
    end=time.monotonic()+seconds
    while time.monotonic()<end:executor.spin_once(timeout_sec=.01)
def check(name,value):
    assert value,name+' '+(controller.message if controller else '')
    report['checks'].append(name)
def nonzero():return any(abs(v)+abs(w)>1e-6 for t,v,w in fixture.outputs if t>time.monotonic()-.15)
def replace_controller(enable):
    global controller
    if controller:
        controller.zero();executor.remove_node(controller);controller.destroy_node();nodes.remove(controller)
    controller=CameraLidarApproach(CONFIG,enable_motion=enable);nodes.append(controller);executor.add_node(controller);spin(1.)
def prepare():
    fixture.visible=True;fixture.pid='P01';fixture.scan_enabled=fixture.raw_enabled=True;fixture.move=True;fixture.surface=1.52
    controller.finish('cancelled','test reset');spin(.7)
    reset=guard.reset(Trigger.Request(),Trigger.Response());assert reset.success,reset.message
    response=controller.preview(Trigger.Request(),Trigger.Response());assert response.success,response.message
    spin(1.8);assert controller.state=='preview',controller.message
def start():
    response=controller.start(Trigger.Request(),Trigger.Response());assert response.success,response.message
try:
    spin(1.8);replace_controller(False);prepare()
    check('distance_preview_without_map_pose_or_odom',controller.lidar_range>1.4 and all(fixture.count_publishers(t)==0 for t in ('/map','/pose','/odom')))
    response=controller.start(Trigger.Request(),Trigger.Response())
    check('preview_only_refuses_start_and_has_no_motion_publisher',not response.success and fixture.count_publishers('/cmd_vel')==0 and not nonzero())
    replace_controller(True);prepare();start();spin(2.6)
    check('approaches_and_stops_at_measured_lidar_standoff',controller.state=='arrived' and controller.lidar_range<=1.25 and not nonzero())
    check('forward_output_and_angular_caps',all(0<=v<=.200001 and abs(w)<=.500001 for _,v,w in fixture.outputs))
    prepare();start();spin(.6);fixture.surface+=.28;spin(.8)
    check('deeper_surface_cannot_replace_the_person_range',not controller.armed and not nonzero())
    prepare();start();spin(.6);fixture.visible=False;spin(.8)
    check('camera_loss_stops',not controller.armed and not nonzero() and fixture.count_publishers('/cmd_vel')==0)
    fixture.visible=True;spin(.4)
    check('camera_reappearance_does_not_restart',not controller.armed and not nonzero())
    prepare();start();spin(.6);fixture.pid='P02';spin(.8)
    check('different_person_stops',not controller.armed and not nonzero())
    prepare();start();spin(.6);fixture.scan_enabled=False;spin(1.1)
    check('lidar_loss_stops',not controller.armed and not nonzero())
    prepare();start();spin(.6);fixture.raw_enabled=False;spin(1.1)
    check('missing_raw_scan_pair_stops',not controller.armed and not nonzero())
    prepare();fixture.move=False;start();spin(3.7)
    check('duration_limit_stops_even_without_encoder_motion',controller.state=='timeout' and not nonzero() and fixture.count_publishers('/cmd_vel')==0)
    report['success']=True
finally:
    if controller:controller.finish('cancelled','test finished')
    spin(.6)
    report['final_zero']=not nonzero()
    (ROOT/'ros-local-results.json').write_text(json.dumps(report,indent=2))
    for n in reversed(nodes):n.destroy_node()
    executor.shutdown();rclpy.shutdown()
print(json.dumps(report,indent=2))
