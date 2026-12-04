"""Synthetic fixture: domain119 only, no physical interfaces."""
import json,math,os,time
from types import SimpleNamespace as NS
from controller import GazeApproach,base,ROOT

def main():
    assert os.environ.get('ROS_DOMAIN_ID')=='119'
    base.rclpy.init();node=GazeApproach(base.Configuration.load(ROOT/'tools/camera_approach/config.json'),
        base.ApproachSettings(linear_mps=.1,angular_rps=.4,max_duration_s=None,stop_distance_m=1.),True)
    assert node.context.get_domain_id()==119
    observer=base.rclpy.create_node('gaze_test_synthetic');publisher=observer.create_publisher(base.String,'/gaze_test/target',1)
    outputs=[];subscription=observer.create_subscription(base.Twist,'/cmd_vel',lambda m:outputs.append((m.linear.x,m.angular.z)),10)
    node.sensors_ready=lambda:None
    distance=1.5;reflect=True;blocked=False;split_reflection=False
    def verified(scan):
        points=[(radius*math.cos(a),radius*math.sin(a)) for radius in ((distance-.06,distance+.06) if split_reflection else (distance,)) for a in (-.02,-.01,0,.01,.02)] if reflect else []
        return NS(points=points,allows=lambda *a:(not blocked,'synthetic obstacle')),dict(x=0.,y=0.,a=0.)
    node.verified_scan=verified
    def spin(seconds,approach=False,heartbeat=True,speed=.1):
        nonlocal distance
        previous=time.monotonic();end=previous+seconds
        while time.monotonic()<end:
            now=time.monotonic()
            if approach:distance=max(.98,distance-speed*(now-previous))
            previous=now
            scan=base.LaserScan();scan.header.stamp=node.get_clock().now().to_msg()
            scan.angle_min=-math.pi;scan.angle_increment=2*math.pi/1080;scan.range_min=.1;scan.range_max=10.
            scan.ranges=[distance if abs(i-540)<=12 else float('inf') for i in range(1080)]
            node.scans.append((scan,time.monotonic()))
            if heartbeat and node.motion_active:node.heartbeat(None,NS())
            base.rclpy.spin_once(node,timeout_sec=.01);base.rclpy.spin_once(observer,timeout_sec=.01)
    def acquire():
        node.one_look=None
        c=node.config
        data=dict(fresh=True,capture_stamp=node.clock(),session_id='synthetic',
                  face_detected=True,facing_robot=True,yaw_deg=0.,pitch_deg=0.,
                  native_width=3840,native_height=2160,
                  head_box=[3840*.47,700,3840*.53,1000])
        node.on_target(NS(data=json.dumps(data)));assert node.target is not None
        spin(.05);response=node.preview(None,NS());assert response.success,response.message
        # No detected body or face after the initial acquisition.
        data['face_detected']=False;data['facing_robot']=False;node.on_target(NS(data=json.dumps(data)))
        spin(.35);assert node.state=='preview',node.message
        # Reproduce dispatch latency: cached distance aged out, fresh scans exist.
        node.lidar_stamp-=.4
        response=node.start(None,NS());assert response.success,response.message
    result={}
    try:
        spin(1.5);acquire()
        assert base.OBSTACLE_STOP_ENABLED is True
        blocked=True;spin(.4)
        assert node.state=='waiting_obstacle' and node.output==(0.,0.)
        base.OBSTACLE_STOP_ENABLED=False;spin(.4)
        assert node.state=='approaching' and node.output!=(0.,0.)
        result['obstacle_on_stops_off_continues']=True
        base.OBSTACLE_STOP_ENABLED=True;blocked=False
        spin(6.,approach=True)
        assert node.state=='arrived',node.message
        assert any(v>0 for v,w in outputs)
        assert node.output==(0.,0.)
        result['single_facing_observation_then_lidar_only']=True
        result['arrived_at_1m']=True
        spin(.6);distance=5.2;acquire()
        reflect=False;spin(.15)
        assert node.motion_active and node.output==(0.,0.)
        reflect=True;spin(.15)
        assert node.motion_active and node.state=='approaching'
        result['brief_missing_reflection_zero_then_recovery']=True
        split_reflection=True;spin(.15)
        assert node.motion_active and node.output==(0.,0.)
        split_reflection=False;spin(.15)
        assert node.motion_active and node.state=='approaching'
        result['ambiguous_reflections_zero_then_recover']=True
        spin(9.,approach=True,speed=.5)
        assert node.state=='arrived' and node.output==(0.,0.),node.message
        result['far_acquisition_beyond_5m_lidar_then_1m_stop']=True
        result['start_refreshes_cached_range_without_relaxing_freshness']=True
        spin(.6);distance=1.5;acquire();reflect=False;spin(.45)
        assert node.state=='error' and node.output==(0.,0.)
        result['lidar_target_loss_stopped']=True
        spin(.6);reflect=True;acquire();spin(1.8,heartbeat=False)
        assert node.state=='error' and node.output==(0.,0.)
        result['supervisor_loss_stopped']=True
        result['passed']=True
        print(json.dumps(result),flush=True)
    finally:
        node.zero();node.destroy_node();observer.destroy_node();base.rclpy.shutdown()

if __name__=='__main__':main()
