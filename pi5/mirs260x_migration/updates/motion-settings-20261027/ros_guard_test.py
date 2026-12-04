"""Isolated ROS 92, fake diagnostics/scans/commands. No physical motor connection."""
import json,math,os,shutil,signal,subprocess,tempfile,time
from pathlib import Path
assert os.environ.get('ROS_DOMAIN_ID')=='92'
import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped,Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String,Float64MultiArray
from std_srvs.srv import Trigger
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
HERE=Path(__file__).resolve().parent
rclpy.init();node=rclpy.create_node('motion_settings_test_domain92')
command=node.create_publisher(Twist,'/cmd_vel',10)
scan_pub=node.create_publisher(LaserScan,'/scan',qos_profile_sensor_data)
diag_pub=node.create_publisher(Float64MultiArray,'/rc_debug',10)
safe=[];status=[]
node.create_subscription(Twist,'/cmd_vel_safe',lambda m:safe.append((time.monotonic(),m.linear.x,m.angular.z)),10)
node.create_subscription(String,'/front_stop/status',lambda m:status.append(json.loads(m.data)),10)
static=StaticTransformBroadcaster(node);tf=TransformStamped();tf.header.frame_id='base_link';tf.child_frame_id='laser'
tf.header.stamp=node.get_clock().now().to_msg();tf.transform.translation.x=.005;tf.transform.translation.y=-.005;tf.transform.translation.z=.405
tf.transform.rotation.z=1.;tf.transform.rotation.w=0.;static.sendTransform(tf)
def pump(seconds,v=0.,w=0.,scan=True):
    until=time.monotonic()+seconds
    while time.monotonic()<until:
        cmd=Twist();cmd.linear.x=v;cmd.angular.z=w;command.publish(cmd)
        msg=Float64MultiArray();msg.data=[0.]*13;msg.data[5]=msg.data[10]=msg.data[11]=1.;diag_pub.publish(msg)
        if scan:
            msg=LaserScan();msg.header.stamp=node.get_clock().now().to_msg();msg.header.frame_id='laser'
            msg.angle_min=-math.pi;msg.angle_max=math.pi-math.pi/360;msg.angle_increment=math.pi/360
            msg.scan_time=.1;msg.range_min=.05;msg.range_max=20.;msg.ranges=[4.]*720;msg.ranges[0]=.25
            scan_pub.publish(msg)
        deadline=time.monotonic()+.05
        while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.005)
results=[]
try:
    for enabled in (True,False):
        with tempfile.TemporaryDirectory(prefix='motion-ros92-') as tmp:
            tools=Path(tmp)/'tools';shutil.copytree(HERE/'candidate/tools',tools,ignore=shutil.ignore_patterns('__pycache__'))
            cfg=tools/'motion_settings.py';text=cfg.read_text().replace('OBSTACLE_STOP_ENABLED = True','OBSTACLE_STOP_ENABLED = '+str(enabled)).replace('MIN_LINEAR_SPEED = 0.10','MIN_LINEAR_SPEED = 0.04').replace('MAX_LINEAR_SPEED = 0.10','MAX_LINEAR_SPEED = 0.12');cfg.write_text(text)
            log=(HERE/('ros-guard-'+str(enabled)+'.log')).open('w')
            child=subprocess.Popen(['python3',str(tools/'front_obstacle_stop.py')],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            try:
                safe.clear();status.clear();pump(5.)
                assert child.poll() is None,'guard exited'
                assert status and status[-1]['obstacle_stop_enabled'] is enabled,status[-1:] if status else []
                client=node.create_client(Trigger,'/front_stop/reset')
                assert client.wait_for_service(timeout_sec=3)
                future=client.call_async(Trigger.Request());pump(.6)
                assert future.done()
                start=time.monotonic();pump(1.2,.3)
                samples=[(v,w) for at,v,w in safe if at>start+.4];assert samples
                if enabled:assert all(v==w==0. for v,w in samples),samples
                else:assert all(abs(v-.12)<1e-8 and w==0. for v,w in samples),(samples,status[-1],str(future.result()))
                start=time.monotonic();pump(.8,-.1,.2)
                assert all(v==w==0. for at,v,w in safe if at>start+.3)
                pump(.4)
                if not enabled:
                    pump(.8,.1);start=time.monotonic();pump(1.2,.1,scan=False)
                    assert all(v==w==0. for at,v,w in safe if at>start+.7)
                    assert status[-1]['latched'] is True
                results.append({'obstacle_stop_enabled':enabled,'near_obstacle_output':samples[-1],
                                'reverse_stopped':True,'stale_scan_stopped':True if not enabled else None,
                                'settings_id':status[-1]['motion_settings_id'],'domain':92})
                node.destroy_client(client)
            finally:
                if child.poll() is None:os.killpg(child.pid,signal.SIGINT)
                child.wait(timeout=10);log.close()
    (HERE/'ros-guard-result.json').write_text(json.dumps(results,indent=2));print(json.dumps(results))
finally:node.destroy_node();rclpy.shutdown()
