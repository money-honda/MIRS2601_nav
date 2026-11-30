"""Isolated domain92: camera identifies, one unclassified LiDAR surface supplies range."""
import json
import math
import threading
import time
from pathlib import Path
from ros_integration_test import Robot,wait
import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String
from std_srvs.srv import Trigger
from person_approach.person_target import Configuration
from person_approach.synthetic_scene import laser_ranges
from front_obstacle_stop import FrontStop
from visual_navigation import VisualNavigation


class CameraPackets:
    def __init__(self,raw,robot):self.raw=raw;self.robot=robot
    def publish(self,message):
        p=json.loads(message.data);r=self.robot
        if p['detected']:
            u=p['bbox'][0]+p['bbox'][2]/2
            distance=math.dist(r.person,(r.x,r.y));width=.15*r.config.fx_px/(distance-r.config.camera_x_m)
            p['bbox']=[u-width/2,80.,width,width*1.2]
            p['body_bbox_xyxy']=[max(0.,u-width*1.6),0.,min(float(r.config.image_width),u+width*1.6),float(r.config.image_height)]
        else:p['body_bbox_xyxy']=None
        message.data=json.dumps(p);self.raw.publish(message)


class SurfaceScans:
    def __init__(self,raw,robot):self.raw=raw;self.robot=robot;self.enabled=True
    def publish(self,message):
        if not self.enabled:return
        r=self.robot;c,s=math.cos(r.a),math.sin(r.a)
        pose=(r.x+c*.005+s*.005,r.y+s*.005-c*.005,r.a+math.pi)
        # One round surface, not two legs. Human recognition is camera-only.
        message.ranges=laser_ranges(people=(),pose=pose,extra_circles=((r.person[0],r.person[1],.17),))
        self.raw.publish(message)


def service(robot,name):
    client=robot.create_client(Trigger,'/camera_approach/'+name)
    try:
        assert client.wait_for_service(timeout_sec=5)
        future=client.call_async(Trigger.Request());wait(lambda:future.done(),robot)
        reply=future.result();assert reply.success,reply.message
    finally:robot.destroy_client(client)


def main():
    rclpy.init();robot=Robot();robot.config=Configuration(camera_x_m=.255,camera_y_m=-.005)
    robot.target=CameraPackets(robot.target,robot);robot.scan=SurfaceScans(robot.scan,robot)
    robot.create_subscription(String,'/camera_approach/status',lambda m:setattr(robot,'status',json.loads(m.data)),10)
    guard=FrontStop();node=VisualNavigation(robot.config,reference_distance=2.)
    executor=SingleThreadedExecutor()
    for n in [robot,guard,node]:executor.add_node(n)
    thread=threading.Thread(target=executor.spin,daemon=True);thread.start();checks=[]
    def prepare():
        time.sleep(.6);service(robot,'preview');wait(lambda:robot.status.get('state')=='preview',robot)
    def start():
        service(robot,'start');wait(lambda:robot.command.linear.x>.01,robot)
    try:
        wait(lambda:robot.status.get('camera_age_s') is not None and robot.status['camera_age_s']<.5,robot)
        prepare();assert robot.count_publishers('/cmd_vel')==0
        assert 1.7<robot.status['distance_m']<2.
        checks.append('preview_no_motor_publisher');print('PASS preview: camera ID + single LiDAR surface range, no leg classifier',flush=True)
        service(robot,'start');wait(lambda:robot.status.get('state')=='arrived',robot,25)
        wait(lambda:robot.count_publishers('/cmd_vel')==0,robot)
        assert all(0<=v<=.100001 for v,w in robot.velocities)
        arrival=math.dist(robot.person,(robot.x,robot.y));assert 1.25<=arrival<=1.55,arrival
        checks.append('lidar_range_standoff_at_10cm_s');print('PASS LiDAR stopping range: '+str(robot.status['distance_m']),flush=True)
        robot.person=(robot.x+2.,robot.y);prepare();start();robot.visible=False
        wait(lambda:robot.status.get('state')=='error',robot);wait(lambda:robot.count_publishers('/cmd_vel')==0,robot)
        robot.visible=True;stopped=robot.x;time.sleep(.8)
        assert abs(robot.x-stopped)<.02 and not robot.status['armed']
        checks.append('camera_loss_stops_without_auto_restart');print('PASS camera loss stops although LiDAR surface remains',flush=True)
        robot.person=(robot.x+2.,robot.y);prepare();start();robot.person_id='99'
        wait(lambda:robot.status.get('state')=='error',robot);wait(lambda:robot.count_publishers('/cmd_vel')==0,robot)
        assert robot.status['person_id']=='7'
        checks.append('other_person_rejected');print('PASS different camera ID rejected',flush=True)
        robot.person_id='7';robot.person=(robot.x+2.,robot.y);prepare();start();robot.freeze_pose=True
        wait(lambda:robot.status.get('state')=='error',robot);wait(lambda:robot.count_publishers('/cmd_vel')==0,robot)
        checks.append('slam_loss_stops');print('PASS loss of SLAM still stops',flush=True)
        robot.freeze_pose=False;robot.person=(robot.x+2.,robot.y);prepare();start();robot.scan.enabled=False
        wait(lambda:robot.status.get('state')=='error',robot);wait(lambda:robot.count_publishers('/cmd_vel')==0,robot)
        checks.append('lidar_loss_stops');print('PASS loss of LiDAR stops although face remains visible',flush=True)
        report=dict(passed=True,ros_domain=92,physical_robot_used=False,checks=checks,
                    arrival_person_centre_distance_m=arrival,maximum_linear_mps=max(v for v,w in robot.velocities),
                    human_classifier='camera_only',distance_source='lidar_surface_without_leg_shape')
        Path(__file__).with_name('ros-camera-range-result.json').write_text(json.dumps(report,indent=2))
    finally:
        node.zero();executor.shutdown(timeout_sec=3);thread.join(3)
        for n in [node,guard,robot]:n.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
