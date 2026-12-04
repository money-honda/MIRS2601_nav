"""Isolated synthetic room with real scan gate and SLAM Toolbox; no /cmd_vel."""
import json,math,os,signal,subprocess,sys,time
from pathlib import Path
import rclpy
from geometry_msgs.msg import Twist,TransformStamped,PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64MultiArray,String
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import StaticTransformBroadcaster
HERE=Path(__file__).resolve().parent
ROOT=Path('/home/mirs2601/mirs260x_migration')
sys.path.insert(0,str(HERE/'candidate/tools'))
from test_stopped_mapping import diagnostic

def main():
    assert os.environ.get('ROS_DOMAIN_ID')=='119' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
    logs=HERE/'ros-verification';logs.mkdir(exist_ok=True);children=[];files=[]
    def launch(cmd,name):
        log=(logs/(name+'.log')).open('w');files.append(log)
        child=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,env=os.environ.copy(),start_new_session=True)
        children.append(child)
    rclpy.init();node=rclpy.create_node('synthetic_stopped_mapping_test')
    safe=node.create_publisher(Twist,'/cmd_vel_safe',10);diag=node.create_publisher(Float64MultiArray,'/rc_debug',10)
    scan_pub=node.create_publisher(LaserScan,'/scan',qos_profile_sensor_data)
    tf=StaticTransformBroadcaster(node);static=TransformStamped();static.header.frame_id='base_link';static.child_frame_id='laser'
    static.transform.rotation.w=1.;tf.sendTransform(static)
    received=[];poses=[];statuses=[];odom=[]
    subs=[node.create_subscription(LaserScan,'/scan_mapping',lambda m:received.append(m.header.stamp.sec+m.header.stamp.nanosec*1e-9),qos_profile_sensor_data),
          node.create_subscription(PoseWithCovarianceStamped,'/pose',lambda m:poses.append(m),10),
          node.create_subscription(String,'/mapping_pause/status',lambda m:statuses.append(json.loads(m.data)),10),
          node.create_subscription(Odometry,'/odom',lambda m:odom.append(m),10)]
    v=w=0.;left=right=0.;x=y=0.;a=math.pi/2;last=time.monotonic();last_scan=0.;send_diag=True
    def step():
        nonlocal x,y,a,last,last_scan
        now=time.monotonic();dt=now-last;last=now
        # Independent synthetic ground truth; no motors exist in this ROS domain.
        actual_w=w*(343.5/360.) if w<0 else w
        mid=a+actual_w*dt/2;x+=v*dt*math.cos(mid);y+=v*dt*math.sin(mid);a+=actual_w*dt
        c=Twist();c.linear.x=v;c.angular.z=w;safe.publish(c)
        if send_diag:
            d=Float64MultiArray();d.data=diagnostic(left,right);diag.publish(d)
        if now-last_scan>=.1:
            last_scan=now;s=LaserScan();ns=node.get_clock().now().nanoseconds-120000000
            s.header.stamp.sec=ns//10**9;s.header.stamp.nanosec=ns%10**9;s.header.frame_id='laser'
            s.angle_min=-math.pi;s.angle_max=math.pi;s.angle_increment=2*math.pi/359
            s.range_min=.05;s.range_max=20.;s.time_increment=.00025;s.scan_time=.1
            ranges=[]
            for i in range(360):
                angle=a+s.angle_min+i*s.angle_increment;dx=math.cos(angle);dy=math.sin(angle);hits=[]
                for wall in (-3.,4.):
                    if abs(dx)>1e-9:
                        t=(wall-x)/dx
                        if t>0 and -2<=y+t*dy<=5:hits.append(t)
                for wall in (-2.,5.):
                    if abs(dy)>1e-9:
                        t=(wall-y)/dy
                        if t>0 and -3<=x+t*dx<=4:hits.append(t)
                ranges.append(min(hits) if hits else float('inf'))
            s.ranges=ranges;scan_pub.publish(s)
        rclpy.spin_once(node,timeout_sec=.02)
    def run(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:step()
    def stamp():return node.get_clock().now().nanoseconds*1e-9
    result={}
    try:
        launch([sys.executable,str(HERE/'candidate/tools/lidar_reference_frame.py')],'reference')
        launch(['ros2','launch','slam_toolbox','online_async_launch.py',
                'slam_params_file:='+str(HERE/'candidate/tools/mobile-mapping/params-lidar-pose-20261013.yaml'),
                'use_sim_time:=false'],'slam')
        deadline=time.monotonic()+20
        while time.monotonic()<deadline and len(poses)<3:step()
        assert len(poses)>=3,'Stopped scans did not initialize real SLAM'
        assert node.count_publishers('/cmd_vel')==0 and node.count_subscribers('/cmd_vel')==0
        intervals=[]
        for mode in ('forward','turn'):
            begin=stamp();v=.1 if mode=='forward' else 0.;w=-1. if mode=='turn' else 0.
            left=30. if mode=='forward' else 60.;right=30. if mode=='forward' else -60.
            run(1.2 if mode=='forward' else .6)
            end=stamp();v=w=left=right=0.;run(3.5)
            leaked=[s for s in received if begin+.1<=s<end+.45]
            assert not leaked,(mode,'moving scans entered SLAM',leaked)
            post=[p for p in poses if p.header.stamp.sec+p.header.stamp.nanosec*1e-9>end+.5]
            assert post,(mode,'No post-stop localization')
            intervals.append({'mode':mode,'start':begin,'stop':end,'moving_scans_admitted':len(leaked),'post_stop_pose_count':len(post)})
        send_diag=False;run(.7);cut=stamp();run(.7)
        assert not [s for s in received if s>cut],'Stale diagnostics admitted a scan'
        assert abs(odom[-1].twist.twist.linear.x)+abs(odom[-1].twist.twist.angular.z)==0.
        send_diag=True;run(1.7);assert received[-1]>cut
        assert all(child.poll() is None for child in children),'A tested process exited'
        result={'passed':True,'domain':119,'raw_velocity_publishers':node.count_publishers('/cmd_vel'),
                'raw_velocity_subscribers':node.count_subscribers('/cmd_vel'),'motion_hardware_used':False,
                'poses':len(poses),'mapping_scans':len(received),'intervals':intervals,
                'stale_diagnostic_blocks_mapping':True,'recovery_after_new_stopped_samples':True,
                'last_mapping_status':statuses[-1]}
        print(json.dumps(result,indent=2),flush=True)
    finally:
        for child in children:
            if child.poll() is None:os.killpg(child.pid,signal.SIGINT)
        for child in children:
            try:child.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGTERM);child.wait(timeout=5)
        for file in files:file.close()
        node.destroy_node();rclpy.shutdown()
        (logs/'result.json').write_text(json.dumps(result,indent=2))
if __name__=='__main__':main()
