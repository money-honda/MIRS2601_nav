"""Real goal controller, SLAM and gated mapping in a synthetic room/domain119."""
import json,math,os,signal,subprocess,sys,time
from pathlib import Path
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist,TransformStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64MultiArray,String
from tf2_ros import StaticTransformBroadcaster
HERE=Path(__file__).resolve().parent;ROOT=Path('/home/mirs2601/mirs260x_migration')
sys.path.insert(0,str(ROOT/'tools'));sys.path.insert(0,str(HERE/'candidate/tools'))
from pin_navigation import PinNavigation,TransformPending
from navigation_policy import POLICY_VERSION,MOTION_SETTINGS_ID

def main():
    assert os.environ.get('ROS_DOMAIN_ID')=='119' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
    logs=HERE/'ros-navigation-verification';logs.mkdir(exist_ok=True);children=[];files=[]
    def launch(cmd,name):
        f=(logs/(name+'.log')).open('w');files.append(f)
        children.append(subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT,env=os.environ.copy(),start_new_session=True))
    rclpy.init();hw=rclpy.create_node('synthetic_hardware_no_motors');nav=PinNavigation()
    executor=SingleThreadedExecutor();executor.add_node(hw);executor.add_node(nav)
    safe=hw.create_publisher(Twist,'/cmd_vel_safe',10);diag=hw.create_publisher(Float64MultiArray,'/rc_debug',10)
    guard=hw.create_publisher(String,'/front_stop/status',10)
    raw=hw.create_publisher(LaserScan,'/scan_raw',qos_profile_sensor_data)
    filtered=hw.create_publisher(LaserScan,'/scan',qos_profile_sensor_data)
    command=[0.,0.,0.];records=[];x=y=0.;a=math.pi/2;last=time.monotonic();last_scan=0.
    def on_command(m):command[:]=[m.linear.x,m.angular.z,time.monotonic()]
    subscription=hw.create_subscription(Twist,'/cmd_vel',on_command,10)
    tf=StaticTransformBroadcaster(hw);static=TransformStamped();static.header.frame_id='base_link';static.child_frame_id='laser'
    static.transform.translation.x=.005;static.transform.translation.y=-.005;static.transform.translation.z=.405
    static.transform.rotation.z=1.;static.transform.rotation.w=0.;tf.sendTransform(static)
    def step():
        nonlocal x,y,a,last,last_scan
        now=time.monotonic();dt=now-last;last=now
        v,w=command[:2] if now-command[2]<.3 else (0.,0.)
        left=max(-100.,min(100.,300.*(v-w*.397/2)));right=max(-100.,min(100.,300.*(v+w*.397/2)))
        if left*right<0 and abs(left+right)<1e-6:
            left=math.copysign(max(abs(left),60.),left);right=math.copysign(max(abs(right),60.),right)
        actual_v=(left+right)/600.;actual_w=(right-left)/(300.*.397)
        mid=a+actual_w*dt/2;x+=actual_v*dt*math.cos(mid);y+=actual_v*dt*math.sin(mid);a+=actual_w*dt
        c=Twist();c.linear.x=v;c.angular.z=w;safe.publish(c)
        d=Float64MultiArray();d.data=[0.,0.,0.,v-w*.397/2,v+w*.397/2,1.,left,right,abs(left),abs(right),1.,1.,0.];diag.publish(d)
        g=String();g.data=json.dumps({'latched':False,'scan_age_s':.05,'scan_reason':'clear',
            'policy_version':POLICY_VERSION,'motion_settings_id':MOTION_SETTINGS_ID,'output_linear':v,'output_angular':w})
        guard.publish(g)
        if now-last_scan>=.1:
            last_scan=now;s=LaserScan();ns=hw.get_clock().now().nanoseconds-120000000
            s.header.stamp.sec=ns//10**9;s.header.stamp.nanosec=ns%10**9;s.header.frame_id='laser'
            s.angle_min=-math.pi;s.angle_max=math.pi;s.angle_increment=2*math.pi/359
            s.range_min=.05;s.range_max=20.;s.time_increment=.00025;s.scan_time=.1
            lx=x+math.cos(a)*.005+math.sin(a)*.005;ly=y+math.sin(a)*.005-math.cos(a)*.005
            ranges=[]
            for i in range(360):
                angle=a+math.pi+s.angle_min+i*s.angle_increment;dx=math.cos(angle);dy=math.sin(angle);hits=[]
                for wall in (-3.,4.):
                    if abs(dx)>1e-9:
                        t=(wall-lx)/dx
                        if t>0 and -2<=ly+t*dy<=5:hits.append(t)
                for wall in (-2.,5.):
                    if abs(dy)>1e-9:
                        t=(wall-ly)/dy
                        if t>0 and -3<=lx+t*dx<=4:hits.append(t)
                ranges.append(min(hits) if hits else float('inf'))
            s.ranges=ranges;raw.publish(s);filtered.publish(s)
        executor.spin_once(timeout_sec=.01)
        records.append({'t':now,'safe':[v,w],'state':nav.state,'x':x,'y':y,'pose_source':nav.pose_source,
                        'slam_age':now-nav.slam_pose_at if nav.slam_pose_at else None})
    result={}
    try:
        launch([sys.executable,str(HERE/'candidate/tools/lidar_reference_frame.py')],'reference')
        launch([sys.executable,str(HERE/'candidate/tools/dynamic_map.py')],'dynamic')
        launch(['ros2','launch','slam_toolbox','online_async_launch.py',
            'slam_params_file:='+str(HERE/'candidate/tools/mobile-mapping/params-lidar-pose-20261013.yaml'),
            'use_sim_time:=false'],'slam')
        deadline=time.monotonic()+25;plan=None;last_error=None
        while time.monotonic()<deadline:
            step()
            try:plan=nav.dispatch('preview',{'distance_m':1.0});break
            except (ValueError,TransformPending) as error:last_error=str(error)
        assert plan,last_error
        run=nav.dispatch('start',{'plan_id':plan['plan_id']});seq=0;beat=0.;deadline=time.monotonic()+45
        while time.monotonic()<deadline:
            step();now=time.monotonic()
            if not nav.active():break
            if now-beat>.2:
                nav.dispatch('heartbeat',{'run_id':run['run_id'],'lease':run['lease'],'seq':seq});seq+=1;beat=now
        assert nav.state=='arrived',(nav.state,nav.message)
        end=time.monotonic()+2
        while time.monotonic()<end:step()
        moving=[r for r in records if any(r['safe'])];pulses=[];begin=None;previous=None
        for row in records:
            if any(row['safe']):
                if begin is None:begin=row['t']
                previous=row['t']
            elif begin is not None:pulses.append(previous-begin);begin=None
        assert max(pulses)>8.,pulses
        assert len(pulses)<=3,pulses
        assert any(r['slam_age'] is not None and r['slam_age']>8. and r['pose_source']=='motion_prediction' and any(r['safe']) for r in records)
        assert any(r['state']=='waiting_stopped_alignment' for r in records)
        assert hw.count_publishers('/cmd_vel')==0
        assert records[-1]['safe']==[0.,0.]
        result={'passed':True,'domain':119,'hardware_used':False,'goal_m':1.0,'final_state':nav.state,
                'motion_pulses':pulses,'simulated_distance_m':math.hypot(x,y),
                'waited_for_stopped_alignment':True,'old_slam_not_mistaken_for_fresh_measurement':True,
                'continuous_for_over_8_seconds':True,'final_raw_publishers':hw.count_publishers('/cmd_vel')}
        print('NAVIGATION_TEST',json.dumps(result,indent=2),flush=True)
    finally:
        nav.zero()
        for child in children:
            if child.poll() is None:os.killpg(child.pid,signal.SIGINT)
        for child in children:
            try:child.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGTERM);child.wait(timeout=5)
        for file in files:file.close()
        (logs/'result.json').write_text(json.dumps(result,indent=2))
        (logs/'samples.json').write_text(json.dumps(records))
        executor.remove_node(nav);executor.remove_node(hw);nav.destroy_node();hw.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
