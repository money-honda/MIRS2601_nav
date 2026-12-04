"""Exercise the real guard tick with synthetic inputs, isolated in domain 92.

The velocity output is replaced with a recorder before any tick is called.
No /cmd_vel publisher is created. No velocity message is sent to ROS.
"""
import copy
import json
import math
import os
from pathlib import Path
import sys
import time

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE/'candidate'))
sys.path.append(str(HERE.parents[1]/'tools'))
os.environ['ROS_DOMAIN_ID']='92'
os.environ['MIRS_SELF_FILTER_CONFIG']=str(HERE/'candidate/self_filter_config.json')
import rclpy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TransformStamped,Twist
from front_obstacle_logic import StopGate
from front_obstacle_stop import FrontStop


class Recorder:
    def __init__(self):self.messages=[]
    def publish(self,message):self.messages.append(copy.deepcopy(message))


def main():
    rclpy.init()
    node=FrontStop()
    node.output=Recorder()
    node.status=Recorder()
    node.endpoints=lambda:True
    node.known_free=lambda x,y:True
    tf=TransformStamped()
    tf.transform.translation.x=.005
    tf.transform.translation.y=-.005
    tf.transform.rotation.z=1.
    tf.transform.rotation.w=0.
    node.buffer.lookup_transform=lambda *args:tf
    cases=[]
    try:
        for degrees in range(0,360,30):
            for distance in (.499,.500,.501):
                for linear,angular in ((.1,0.),(0.,.2)):
                    node.gate=StopGate()
                    scan=LaserScan()
                    scan.header.frame_id='laser'
                    scan.header.stamp=node.get_clock().now().to_msg()
                    scan.angle_min=-math.pi
                    scan.angle_increment=math.pi/360
                    scan.range_min=.05
                    scan.range_max=12.
                    values=[6.]*720
                    values[degrees*2]=distance
                    scan.ranges=values
                    command=Twist()
                    command.linear.x=linear
                    command.angular.z=angular
                    node.on_command(command)
                    node.on_scan(scan)
                    node.tick()
                    out=node.output.messages[-1]
                    stopped=abs(out.linear.x)+abs(out.angular.z)<1e-9
                    assert stopped==(distance<=.5),(degrees,distance,linear,angular,stopped,node.reason,node.live.healthy,node.live.laser,node.live.self_model.laser)
                    cases.append([degrees,distance,linear,angular,stopped])
        for linear in (-.1,-1e-12,-10.):
            for angular in (-.2,0.,.2):
                node.gate=StopGate()
                scan.ranges=[6.]*720
                scan.header.stamp=node.get_clock().now().to_msg()
                command=Twist()
                command.linear.x=linear
                command.angular.z=angular
                node.on_command(command)
                node.on_scan(scan)
                node.tick()
                out=node.output.messages[-1]
                status=json.loads(node.status.messages[-1].data)
                assert out.linear.x==0. and out.angular.z==0.
                assert status['motion_reason']=='reverse_disabled'
                assert status['reverse_enabled'] is False
        # Profile/TF mismatch must block even pure rotation.
        tf.transform.translation.x=.02
        scan.ranges=[6.]*720
        scan.header.stamp=node.get_clock().now().to_msg()
        command.linear.x=0.
        command.angular.z=.2
        node.gate=StopGate()
        node.on_command(command)
        node.on_scan(scan)
        node.tick()
        out=node.output.messages[-1]
        assert not node.healthy and out.linear.x==0. and out.angular.z==0.
        result={'passed':True,'domain':92,'synthetic_guard_cases':len(cases),'reverse_rejection_cases':9,
                'pose_mismatch_rotation_stopped':True,'velocity_messages_published':0,
                'raw_velocity_publisher_created':False}
        (HERE/'ros-guard-result.json').write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps(result),flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':main()
