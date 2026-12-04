"""Actual slam_toolbox with synthetic scans in isolated ROS domain 92. No commands."""
import json,math,os,signal,subprocess,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped
HERE=Path(__file__).resolve().parent
env=dict(os.environ,ROS_DOMAIN_ID='92');env.pop('FASTRTPS_DEFAULT_PROFILES_FILE',None)
assert os.environ['ROS_DOMAIN_ID']=='92'
processes=[];logs=[]
try:
    for name,cmd in [('reference',['python3',str(HERE/'candidate/tools/lidar_reference_frame.py')]),
        ('slam',['ros2','launch',str(HERE/'candidate/tools/mobile-mapping/mapping.launch.py'),
                 'laser_x:=0.005','laser_y:=-0.005','laser_z:=0.405','laser_yaw:=3.141592653589793'])]:
        log=(HERE/('simulation-'+name+'.log')).open('w');logs.append(log)
        processes.append(subprocess.Popen(cmd,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
    rclpy.init();node=rclpy.create_node('synthetic_scans_no_encoders')
    pub=node.create_publisher(LaserScan,'/scan',qos_profile_sensor_data);poses=[]
    node.create_subscription(PoseWithCovarianceStamped,'/pose',lambda m:poses.append((m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w)),10)
    angles=np.linspace(-math.pi,math.pi,720,endpoint=False)
    # Asymmetric room plus two interior boxes removes repeated-wall ambiguity.
    segments=[(-3,-2,4,-2),(4,-2,4,5),(4,5,-3,5),(-3,5,-3,-2),
              (1.2,1.5,1.6,1.5),(1.6,1.5,1.6,2),(1.6,2,1.2,2),(1.2,2,1.2,1.5),
              (-1.7,-.6,-1.2,-.6),(-1.2,-.6,-1.2,0),(-1.2,0,-1.7,0),(-1.7,0,-1.7,-.6)]
    def ranges(y,yaw):
        # Physical base starts at yaw pi/2, advances map +Y then turns left.
        lx=.005*math.cos(yaw)+.005*math.sin(yaw)
        ly=y+.005*math.sin(yaw)-.005*math.cos(yaw)
        dx=np.cos(angles+yaw+math.pi);dy=np.sin(angles+yaw+math.pi);out=np.full(720,np.inf)
        for x1,y1,x2,y2 in segments:
            sx=x2-x1;sy=y2-y1;den=dx*sy-dy*sx
            with np.errstate(divide='ignore',invalid='ignore'):
                t=((x1-lx)*sy-(y1-ly)*sx)/den;u=((x1-lx)*dy-(y1-ly)*dx)/den
            out=np.minimum(out,np.where((t>0)&(u>=0)&(u<=1),t,np.inf))
        return out.tolist()
    start=time.monotonic();first=None;last=None
    while time.monotonic()-start<30:
        t=time.monotonic()-start
        distance=max(0.,min(.4,(t-7)*.04));rotation=max(0.,min(.15,(t-18)*.025))
        msg=LaserScan();msg.header.frame_id='laser';msg.header.stamp=node.get_clock().now().to_msg()
        msg.angle_min=-math.pi;msg.angle_max=float(angles[-1]);msg.angle_increment=2*math.pi/720
        msg.scan_time=.1;msg.time_increment=0.;msg.range_min=.05;msg.range_max=20.;msg.ranges=ranges(distance,math.pi/2+rotation)
        pub.publish(msg)
        until=time.monotonic()+.1
        while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.01)
        if t>5 and t<7 and poses:first=poses[-1]
        if t>28 and poses:last=poses[-1]
    if first is None or last is None:raise RuntimeError('Simulation produced no fresh SLAM poses')
    movement=math.hypot(last[0]-first[0],last[1]-first[1])
    angle=lambda p:2*math.atan2(p[2],p[3])
    delta=(angle(last)-angle(first)+math.pi)%(2*math.pi)-math.pi
    result={'pose_count':len(poses),'initial':first,'final':last,'translation_m':movement,'rotation_rad':delta,
            'expected_translation_m':.4,'expected_rotation_rad':.15,'encoder_subscriptions':0,'motor_command_publishers':node.count_publishers('/cmd_vel')+node.count_publishers('/cmd_vel_safe')}
    (HERE/'simulation-result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
    assert .3<movement<.5 and abs(delta-.15)<.08,result
    assert result['motor_command_publishers']==0
finally:
    for process in processes:
        if process.poll() is None:os.killpg(process.pid,signal.SIGINT)
    for process in processes:
        try:process.wait(timeout=10)
        except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGTERM)
    for log in logs:log.close()
    if rclpy.ok():node.destroy_node();rclpy.shutdown()
