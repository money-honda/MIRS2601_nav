"""Isolated ROS 119 synthetic controller test. No real sensor/motor interfaces."""
from pathlib import Path
import sys,time,math,json
from dataclasses import replace
from types import SimpleNamespace as NS

HERE=Path(__file__).resolve().parent
ROOT=Path('/home/mirs2601/mirs260x_migration')
sys.path[:0]=[str(HERE/'candidate/tools/camera_approach'),str(ROOT/'tools/camera_approach'),str(ROOT/'tools')]
import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from person_approach.person_target import CameraTarget,Configuration
from camera_lidar_navigation import CameraLidarApproach,ApproachSettings

def main():
    rclpy.init()
    assert rclpy.get_default_context().get_domain_id()==119
    node=CameraLidarApproach(Configuration.load(ROOT/'tools/camera_approach/config.json'),
                             settings=ApproachSettings(linear_mps=.1,angular_rps=.4),enable_motion=True)
    observer=rclpy.create_node('one_look_synthetic_observer')
    outputs=[]
    subscription=observer.create_subscription(Twist,'/cmd_vel',lambda m:outputs.append((m.linear.x,m.angular.z)),10)
    camera_publisher=observer.create_publisher(String,'/person_target',1)
    node.sensors_ready=lambda:None  # Synthetic fixture; production sensor gate is unchanged.
    distance=1.5
    def verified(scan):
        points=[(distance*math.cos(a),distance*math.sin(a)) for a in (-.02,-.01,0.,.01,.02)]
        return NS(points=points,allows=lambda *a:(True,'synthetic')),dict(x=0.,y=0.,a=0.)
    node.verified_scan=verified
    def scan():
        msg=LaserScan();msg.header.stamp=node.get_clock().now().to_msg()
        msg.angle_min=-math.pi;msg.angle_increment=2*math.pi/1080;msg.range_min=.1;msg.range_max=10.
        msg.ranges=[distance if min(i,1080-i)<=12 else float('inf') for i in range(1080)]
        # Forward is angle zero, at the middle of this synthetic scan.
        msg.ranges=[distance if abs(i-540)<=12 else float('inf') for i in range(1080)]
        node.scans.append((msg,time.monotonic()))
    def spin(seconds,advance=False,heartbeat=True):
        nonlocal distance
        began=time.monotonic();initial=distance;end=began+seconds
        while time.monotonic()<end:
            if advance:distance=max(.98,initial-.045*(time.monotonic()-began))
            scan()
            if heartbeat and node.motion_active:node.heartbeat(None,NS(success=False,message=''))
            rclpy.spin_once(node,timeout_sec=.01);rclpy.spin_once(observer,timeout_sec=.01)

    def acquire():
        now=node.clock()
        node.target=CameraTarget('synthetic:session',1,now,now,True,True,'P02',
                                (610.,300.,60.,60.),0.,0.,1280,720,'camera_front_optical')
        node.body_box=[550.,280.,730.,700.]
        scan();response=node.preview(None,NS(success=False,message=''))
        assert response.success,response.message
        node.target=replace(node.target,detected=False,identity_confirmed=False,bbox=None)
        spin(.35)
        assert node.state=='preview',node.message
        response=node.start(None,NS(success=False,message=''))
        assert response.success,response.message

    report={}
    try:
        spin(2.)
        assert node.settings.max_duration_s is None
        response=node.start(None,NS(success=False,message=''));assert not response.success
        acquire();start=time.monotonic();spin(12.,advance=True)
        assert node.state=='arrived',node.message
        assert time.monotonic()-start>8.
        assert node.lidar_range<=1.0
        assert any(v>0 for v,w in outputs)
        assert outputs[-1]==(0.,0.) and not node.motion_active
        spin(.7);distance=1.5;acquire();spin(8.7)
        assert node.state=='error' and '8秒' in node.message,node.message
        assert outputs[-1]==(0.,0.) and not node.motion_active
        spin(.7);distance=1.5;acquire();spin(2.,heartbeat=False)
        assert node.state=='error' and '接続' in node.message,node.message
        assert outputs[-1]==(0.,0.) and not node.motion_active
        assert all(0<=v<=.100001 and abs(w)<=.400001 for v,w in outputs)
        report=dict(passed=True,domain=119,synthetic_only=True,continued_beyond_3_and_8_seconds=True,
                    arrived_at_1m=True,no_progress_stopped=True,supervisor_loss_stopped=True,
                    final_zero=True,samples=len(outputs))

    finally:
        node.zero();node.destroy_node();observer.destroy_node();rclpy.shutdown()
        (HERE/'ros-test-result.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report),flush=True)

if __name__=='__main__':main()
