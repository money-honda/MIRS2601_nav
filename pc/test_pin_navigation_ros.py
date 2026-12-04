"""End-to-end synthetic robot in domain 92, gateway 8768; never drives domain 90."""
import concurrent.futures,json,math,os,subprocess,threading,time,urllib.request,urllib.error
from pathlib import Path
from ros_test_transport import configure
configure(92)
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from geometry_msgs.msg import Twist,TransformStamped,PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String,Float64MultiArray
from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster

class SyntheticRobot(Node):
    def __init__(self):
        super().__init__('synthetic_pin_nav_robot');self.x=0.;self.y=0.;self.a=math.pi/2
        self.cmd=Twist();self.cmd_at=0.;self.obstacle=False;self.drop_tf=False;self.total_commands=0
        self.tf_delay_ns=1000000
        q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.map_pub=self.create_publisher(OccupancyGrid,'/map_dynamic',q)
        self.guard_pub=self.create_publisher(String,'/front_stop/status',10)
        self.scan_pub=self.create_publisher(LaserScan,'/scan',10)
        self.diag_pub=self.create_publisher(Float64MultiArray,'/rc_debug',10)
        self.pose_pub=self.create_publisher(PoseWithCovarianceStamped,'/pose',10)
        self.safe_pub=self.create_publisher(Twist,'/cmd_vel_safe',10)
        self.create_subscription(Twist,'/cmd_vel_safe',lambda m:None,10)
        self.create_subscription(Twist,'/cmd_vel',self.command,10)
        self.tf=TransformBroadcaster(self);self.static=StaticTransformBroadcaster(self)
        t=TransformStamped();t.header.frame_id='base_link';t.child_frame_id='laser';t.header.stamp=self.get_clock().now().to_msg();t.transform.rotation.w=1.;self.static.sendTransform(t)
        self.last=time.monotonic();self.last_map=0.;self.create_timer(.05,self.tick)
    def command(self,m):self.cmd=m;self.cmd_at=time.monotonic();self.total_commands+=1
    def tick(self):
        now=time.monotonic();dt=min(.1,now-self.last);self.last=now
        if now-self.cmd_at<.3 and not self.obstacle:
            self.x+=self.cmd.linear.x*math.cos(self.a)*dt;self.y+=self.cmd.linear.x*math.sin(self.a)*dt
            self.a+=self.cmd.angular.z*dt
        stamp=self.get_clock().now().to_msg()
        if not self.drop_tf:
            t=TransformStamped();t.header.frame_id='map';t.child_frame_id='base_link'
            t.header.stamp=rclpy.time.Time(nanoseconds=stamp.sec*1000000000+stamp.nanosec-self.tf_delay_ns).to_msg()
            t.transform.translation.x=self.x;t.transform.translation.y=self.y
            t.transform.rotation.z=math.sin(self.a/2);t.transform.rotation.w=math.cos(self.a/2);self.tf.sendTransform(t)
        msg=String();msg.data=json.dumps({'policy_version':5,'latched':False,'scan_age_s':.01,'scan_reason':'front_obstacle' if self.obstacle else 'clear','reason':'front_obstacle' if self.obstacle else 'clear'})
        self.guard_pub.publish(msg)
        scan=LaserScan();scan.header.frame_id='laser';scan.header.stamp=stamp;scan.angle_min=-math.pi;scan.angle_increment=2*math.pi/360
        scan.range_min=.1;scan.range_max=20.;scan.ranges=[3.]*360
        if self.obstacle:scan.ranges[180]=.45
        self.scan_pub.publish(scan)
        diag=Float64MultiArray();diag.data=[0.]*12;self.diag_pub.publish(diag)
        pose=PoseWithCovarianceStamped();pose.header.frame_id='map';pose.header.stamp=stamp
        pose.pose.pose.position.x=self.x;pose.pose.pose.position.y=self.y
        pose.pose.pose.orientation.z=math.sin(self.a/2);pose.pose.pose.orientation.w=math.cos(self.a/2)
        self.pose_pub.publish(pose)
        if now-self.last_map>1:
            m=OccupancyGrid();m.header.frame_id='map';m.header.stamp=stamp;m.info.width=200;m.info.height=200;m.info.resolution=.05
            m.info.origin.position.x=-5.;m.info.origin.position.y=-5.;m.info.origin.orientation.w=1.;m.data=[0]*40000;self.map_pub.publish(m);self.last_map=now

def request(op,body=None):
    req=urllib.request.Request('http://127.0.0.1:8768/'+op,data=json.dumps(body).encode() if body is not None else None,headers={'Content-Type':'application/json'})
    try:
        with urllib.request.urlopen(req,timeout=4) as response:return json.load(response)
    except urllib.error.HTTPError as error:return json.load(error)

def wait_for(predicate,timeout=8):
    end=time.monotonic()+timeout
    while time.monotonic()<end:
        try:
            result=predicate()
            if result:return result
        except OSError:pass
        time.sleep(.1)
    raise AssertionError('Timeout')

def main():
    rclpy.init();robot=SyntheticRobot();thread=threading.Thread(target=rclpy.spin,args=(robot,),daemon=True);thread.start()
    child=subprocess.Popen(['python3',str(Path(__file__).with_name('pin_navigation.py')),'--port','8768'],env=os.environ.copy())
    try:
        wait_for(lambda:request('status').get('guard_fresh'));time.sleep(1)
        before=robot.total_commands
        preview=request('preview',{'x':0.,'y':.65});assert preview.get('ok'),preview
        time.sleep(.3);assert robot.total_commands==before,'Preview published velocity'
        started=request('start',{'plan_id':preview['plan_id']});assert started.get('ok'),started
        initial=(robot.x,robot.y);time.sleep(.8)
        assert math.dist(initial,(robot.x,robot.y))<.005,'Moved before browser heartbeat'
        key={'run_id':started['run_id'],'lease':started['lease']};seq=0
        begin=time.monotonic();blocked_at=None;resumed=False;stopped_pose=None
        while time.monotonic()-begin<25:
            seq+=1;request('heartbeat',{**key,'seq':seq})
            status=request('status')
            if robot.y>.15 and blocked_at is None:
                robot.obstacle=True;blocked_at=time.monotonic();stopped_pose=robot.y
            if blocked_at and time.monotonic()-blocked_at>1:
                assert robot.y-stopped_pose<.04,'Did not stop for obstacle';robot.obstacle=False;resumed=True;blocked_at=math.inf
            if status.get('state')=='arrived':break
            assert status.get('state')!='error',status
            time.sleep(.2)
        assert status['state']=='arrived' and resumed,status
        assert abs(robot.y-.65)<=.14,(robot.x,robot.y)
        time.sleep(.8);assert robot.count_publishers('/cmd_vel')==0,'Publisher not released after arrival'
        preview=request('preview',{'x':.6,'y':robot.y});assert preview.get('ok'),preview
        started=request('start',{'plan_id':preview['plan_id']});assert started.get('ok'),started
        key={'run_id':started['run_id'],'lease':started['lease']};seq=0;begin=time.monotonic()
        while time.monotonic()-begin<25:
            seq+=1;request('heartbeat',{**key,'seq':seq});status=request('status')
            if status.get('state')=='arrived':break
            assert status.get('state')!='error',status
            time.sleep(.2)
        assert status['state']=='arrived' and abs(robot.x-.6)<.14,status
        time.sleep(.8)
        preview=request('preview',{'x':0.,'y':robot.y+.8});assert preview.get('ok'),preview
        started=request('start',{'plan_id':preview['plan_id']});assert started.get('ok'),started
        time.sleep(11);status=request('status');assert status['state']=='error' and '接続' in status['message'],status
        y=robot.y;time.sleep(.5);assert abs(robot.y-y)<.01,'Moved after heartbeat timeout'
        time.sleep(.5)
        preview=request('preview',{'x':0.,'y':robot.y+.8});assert preview.get('ok'),preview
        started=request('start',{'plan_id':preview['plan_id']});assert started.get('ok'),started
        request('stop',{});wait_for(lambda:request('status').get('state')=='cancelled')
        time.sleep(.8);assert robot.count_publishers('/cmd_vel')==0
        initial=(robot.x,robot.y,robot.a)
        target=(robot.x-.3*math.cos(robot.a),robot.y-.3*math.sin(robot.a))
        preview=request('preview',{'x':target[0],'y':target[1]})
        assert preview.get('ok') and preview.get('travel_direction')=='reverse',preview
        started=request('start',{'plan_id':preview['plan_id']});assert started.get('ok'),started
        key={'run_id':started['run_id'],'lease':started['lease']};seq=0;begin=time.monotonic();velocities=[]
        while time.monotonic()-begin<18:
            seq+=1;request('heartbeat',{**key,'seq':seq});status=request('status')
            velocities.append(robot.cmd.linear.x)
            if status.get('state')=='arrived':break
            assert status.get('state')!='error',status
            time.sleep(.1)
        assert status.get('state')=='arrived',status
        assert math.dist((robot.x,robot.y),target)<=.055
        assert abs(robot.a-initial[2])<.15,'Reverse made an unnecessary half turn'
        assert any(v<-.01 for v in velocities) and all(-.100001<=v<=0 for v in velocities),velocities
        print('PASS domain92 with 1ms TF delay: preview does not move; straight and turning arrival; obstacle stop/resume; no-heartbeat start stays stopped; timeout and cancel release publisher')
        print('PASS domain92: 30cm rear goal selects reverse, stays below 10cm/s, arrives within 5cm without half turn')
    finally:
        child.terminate();child.wait(timeout=6);rclpy.shutdown();thread.join(timeout=3);robot.destroy_node()
if __name__=='__main__':main()
