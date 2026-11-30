"""Isolated domain 91; no connection to the robot command domain 90."""
import os,subprocess,time,json
from pathlib import Path
from ros_test_transport import configure
configure(91)
import rclpy
from geometry_msgs.msg import Twist,TransformStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster
rclpy.init(); n=rclpy.create_node('isolated_front_stop_test')
scanpub=n.create_publisher(LaserScan,'/scan',10); cmdpub=n.create_publisher(Twist,'/cmd_vel',10)
outputs=[]; statuses=[]
n.create_subscription(Twist,'/cmd_vel_safe',lambda m:outputs.append((m.linear.x,m.angular.z)),10)
n.create_subscription(String,'/front_stop/status',lambda m:statuses.append(json.loads(m.data)),10)
tfpub=StaticTransformBroadcaster(n)
tf=TransformStamped(); tf.header.frame_id='base_link';tf.child_frame_id='laser';tf.transform.rotation.w=1.;tf.header.stamp=n.get_clock().now().to_msg();tfpub.sendTransform(tf)
child=subprocess.Popen(['python3',str(Path(__file__).with_name('front_obstacle_stop.py'))],env=os.environ.copy())
def phase(seconds,obstacle=False,scans=True,speed=.1,distance=.49,rear=False):
    outputs.clear(); statuses.clear(); end=time.monotonic()+seconds
    while time.monotonic()<end:
        cmd=Twist();cmd.linear.x=float(speed);cmdpub.publish(cmd)
        if scans:
            msg=LaserScan();msg.header.frame_id='laser';msg.header.stamp=n.get_clock().now().to_msg()
            msg.angle_min=-3.1415926;msg.angle_increment=3.1415926/180;msg.angle_max=3.1415926
            msg.range_min=.1;msg.range_max=20.;msg.ranges=[3.]*361
            if obstacle: msg.ranges[0 if rear else 180]=distance
            scanpub.publish(msg)
        rclpy.spin_once(n,timeout_sec=.05)
    return outputs[-10:],statuses[-1] if statuses else None
try:
    phase(3,speed=0) # Discovery and valid scan before any request.
    out,status=phase(1)
    assert out and any(x>.09 for x,z in out),(out,status)
    out,status=phase(1,speed=.5)
    assert out and any(abs(x-.3)<1e-6 for x,z in out) and all(x<=.300001 for x,z in out),(out,status)
    assert status['policy_version']==5
    out,status=phase(1,obstacle=True,distance=1.8,speed=.5)
    assert out and all(x<=.100001 for x,z in out) and not status['latched'],(out,status)
    out,status=phase(1,obstacle=True)
    assert out and all(x==0 and z==0 for x,z in out) and not status['latched'],(out,status)
    out,status=phase(.3)
    assert all(x==0 for x,z in out),(out,status)
    out,status=phase(1)
    assert any(x>.09 for x,z in out) and not status['latched'],(out,status)
    phase(.5,speed=0)
    client=n.create_client(Trigger,'/front_stop/reset');assert client.wait_for_service(timeout_sec=3)
    f=client.call_async(Trigger.Request());rclpy.spin_until_future_complete(n,f,timeout_sec=3);assert f.done() and f.result().success
    out,status=phase(1)
    assert any(x>.09 for x,z in out),(out,status)
    out,status=phase(1,speed=-.08)
    assert any(x<-.07 for x,z in out),(out,status)
    out,status=phase(1,obstacle=True,rear=True,speed=-.08)
    assert all(x==0 for x,z in out) and not status['latched'],(out,status)
    out,status=phase(1.2,speed=-.08)
    assert any(x<-.07 for x,z in out),(out,status)
    out,status=phase(1.2,scans=False)
    assert all(x==0 for x,z in out) and status['latched'],(out,status)
    out,status=phase(1)
    assert all(x==0 for x,z in out) and status['latched'],(out,status)
    print('PASS domain91: obstacle stop, .5s clearance wait, automatic resume, reset, stale-scan fault remains stopped')
finally:
    child.terminate();child.wait(timeout=5);n.destroy_node();rclpy.shutdown()
