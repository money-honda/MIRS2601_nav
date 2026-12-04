"""Loopback-only domain92 integration; simulated sensors/motors, never domain90."""
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.path.append(str(Path(__file__).resolve().parent.parent/'person_approach'))
from ros_test_transport import configure
configure(92)
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import Twist, TransformStamped, PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String, Float64MultiArray
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from person_approach.person_target import Configuration
from person_approach.synthetic_scene import camera_packet, laser_ranges
from front_obstacle_stop import FrontStop
from camera_navigation import CameraApproachNavigation as PersonNavigation


class Robot(Node):
    def __init__(self):
        super().__init__('synthetic_person_robot')
        self.x = self.y = self.a = 0.
        self.person = (2., 0.)
        self.visible = True; self.person_id = '7'; self.freeze_pose = False
        self.command = Twist(); self.command_at = 0.; self.velocities = []
        self.status = {}; self.target_seq = 0
        self.config = Configuration()
        self.scan = self.create_publisher(LaserScan, '/scan', 10)
        self.target = self.create_publisher(String, '/person_target', 1)
        self.diag = self.create_publisher(Float64MultiArray, '/rc_debug', 10)
        self.pose = self.create_publisher(PoseWithCovarianceStamped, '/pose', 10)
        q = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map = self.create_publisher(OccupancyGrid, '/map_dynamic', q)
        self.create_subscription(Twist, '/cmd_vel_safe', self.on_command, 10)
        self.create_subscription(String, '/person_approach/status', lambda m:setattr(self, 'status', json.loads(m.data)), 10)
        self.tf = TransformBroadcaster(self); self.static = StaticTransformBroadcaster(self)
        msg = TransformStamped(); msg.header.frame_id = 'base_link'; msg.child_frame_id = 'laser'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.transform.translation.x=.005;msg.transform.translation.y=-.005
        msg.transform.rotation.z=1.;msg.transform.rotation.w=0.
        self.static.sendTransform(msg)
        self.last = time.monotonic(); self.map_at = 0.
        self.create_timer(.05, self.tick)

    def on_command(self, message):
        self.command = message; self.command_at = time.monotonic()
        self.velocities.append((message.linear.x, message.angular.z))

    def tick(self):
        now = time.monotonic(); dt = min(.1, now-self.last); self.last = now
        if now-self.command_at < .3:
            self.x += self.command.linear.x*math.cos(self.a)*dt
            self.y += self.command.linear.x*math.sin(self.a)*dt
            self.a += self.command.angular.z*dt
        stamp = self.get_clock().now().to_msg()
        tf = TransformStamped(); tf.header.frame_id = 'map'; tf.child_frame_id = 'base_link'
        tf.header.stamp = rclpy.time.Time(nanoseconds=stamp.sec*10**9+stamp.nanosec-1000000).to_msg()
        tf.transform.translation.x = self.x; tf.transform.translation.y = self.y
        tf.transform.rotation.z = math.sin(self.a/2); tf.transform.rotation.w = math.cos(self.a/2)
        self.tf.sendTransform(tf)
        scan = LaserScan(); scan.header.stamp = stamp; scan.header.frame_id = 'laser'
        scan.angle_min = -math.pi; scan.angle_increment = 2*math.pi/1080
        scan.range_min = .05; scan.range_max = 20.
        c,s=math.cos(self.a),math.sin(self.a)
        laser_pose=(self.x+c*.005+s*.005,self.y+s*.005-c*.005,self.a+math.pi)
        scan.ranges = laser_ranges((self.person,), laser_pose)
        self.scan.publish(scan)
        self.target_seq += 1
        packet = camera_packet(stamp.sec+stamp.nanosec*1e-9, self.config, self.person, (self.x, self.y, self.a),
                               person_id=self.person_id, seq=self.target_seq,
                               detected=self.visible, bbox=None if not self.visible else camera_packet(time.time(), self.config, self.person,
                                                                                                    (self.x,self.y,self.a))['bbox'])
        target = String(); target.data = json.dumps(packet); self.target.publish(target)
        diag = Float64MultiArray(); diag.data = [0.]*12; self.diag.publish(diag)
        if not self.freeze_pose:
            pose = PoseWithCovarianceStamped(); pose.header.frame_id = 'map'; pose.header.stamp = stamp
            pose.pose.pose.position.x = self.x; pose.pose.pose.position.y = self.y
            pose.pose.pose.orientation.z = math.sin(self.a/2); pose.pose.pose.orientation.w = math.cos(self.a/2)
            self.pose.publish(pose)
        if now-self.map_at > 1.:
            self.map_at = now
            m = OccupancyGrid(); m.header.stamp = stamp; m.header.frame_id = 'map'
            m.info.width = m.info.height = 200; m.info.resolution = .05
            m.info.origin.position.x = m.info.origin.position.y = -5.; m.info.origin.orientation.w = 1.
            m.data = [0]*40000; self.map.publish(m)


def wait(predicate, robot, seconds=12.):
    end = time.monotonic()+seconds
    while time.monotonic() < end:
        if predicate(): return
        time.sleep(.05)
    raise AssertionError({'status':robot.status, 'nodes':robot.get_node_names(),
                          'status_publishers':robot.count_publishers('/person_approach/status')})


def service(robot, name):
    client = robot.create_client(Trigger, '/person_approach/'+name)
    try:
        assert client.wait_for_service(timeout_sec=8), name
        future = client.call_async(Trigger.Request())
        wait(lambda:future.done(), robot)
        reply = future.result()
        assert reply.success, reply.message
    finally:
        robot.destroy_client(client)


def main():
    root = Path(__file__).resolve().parent
    rclpy.init(); robot = Robot(); guard = FrontStop()
    preview = PersonNavigation(Configuration())
    executor = SingleThreadedExecutor()
    for node in (robot, guard, preview): executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True); thread.start()
    active = None
    try:
        wait(lambda:robot.status.get('map_fresh') and robot.status.get('guard_fresh') and robot.status.get('camera_received') and robot.status.get('slam_pose_age_s',99) < .5, robot)
        time.sleep(.5)
        service(robot, 'arm')
        wait(lambda:robot.status.get('state') == 'preview', robot)
        assert robot.count_publishers('/cmd_vel') == 0
        assert math.hypot(robot.x, robot.y) < .001
        service(robot, 'stop'); executor.remove_node(preview); preview.destroy_node(); preview = None; time.sleep(.5)
        print('PASS domain92: preview chooses a standoff goal but creates no motion publisher', flush=True)
        robot.status = {}
        active = PersonNavigation(Configuration(calibrated=True), enable_motion=False)
        executor.add_node(active)
        wait(lambda:robot.status.get('motion_enabled') is False and robot.status.get('state') == 'idle' and robot.status.get('map_fresh') and robot.status.get('guard_fresh'), robot)
        time.sleep(.5); service(robot, 'arm'); wait(lambda:robot.status.get('state') == 'preview', robot); service(robot, 'enable_motion')
        wait(lambda:robot.status.get('state') == 'arrived', robot, seconds=28.)
        assert 1. <= math.dist((robot.x, robot.y), robot.person) <= 1.25, (robot.x, robot.status)
        arrival_distance = math.dist((robot.x, robot.y), robot.person)
        assert any(v > .01 for v, _ in robot.velocities)
        assert all(0 <= v <= .100001 for v, _ in robot.velocities)
        wait(lambda:robot.count_publishers('/cmd_vel') == 0, robot)
        print('PASS domain92: camera -> real laser clustering -> map path -> guarded forward output -> standoff arrival; <=10cm/s', flush=True)
        robot.person = (robot.x+2., 0.); time.sleep(.5); service(robot, 'arm'); wait(lambda:robot.status.get('state') == 'preview', robot); service(robot, 'enable_motion')
        wait(lambda:robot.command.linear.x > .02, robot)
        robot.visible = False
        wait(lambda:robot.status.get('state') == 'error' and not robot.status.get('armed'), robot)
        wait(lambda:abs(robot.command.linear.x)+abs(robot.command.angular.z) < 1e-6, robot)
        stopped = robot.x; robot.visible = True; time.sleep(1.2)
        assert robot.count_publishers('/cmd_vel') == 0 and abs(robot.x-stopped) < .015
        print('PASS domain92: lost target stops, releases publisher and cannot restart just because a face returns', flush=True)
        service(robot, 'arm'); wait(lambda:robot.status.get('state') == 'preview', robot); service(robot, 'enable_motion'); wait(lambda:robot.command.linear.x > .02, robot)
        robot.person_id = '99'
        wait(lambda:robot.status.get('state') == 'error', robot)
        assert robot.status['person_id'] == '7'
        wait(lambda:robot.count_publishers('/cmd_vel') == 0, robot)
        print('PASS domain92: another ID stops the locked run without following the replacement', flush=True)
        robot.person_id = '7'; time.sleep(.5); service(robot, 'arm'); wait(lambda:robot.status.get('state') == 'preview', robot); service(robot, 'enable_motion')
        wait(lambda:robot.command.linear.x > .02, robot)
        robot.freeze_pose = True
        wait(lambda:robot.status.get('state') == 'error', robot)
        wait(lambda:robot.count_publishers('/cmd_vel') == 0, robot)
        assert abs(robot.command.linear.x)+abs(robot.command.angular.z) < 1e-6
        print('PASS domain92: fresh camera/scan/TF cannot conceal loss of SLAM poses', flush=True)
        report = {'passed': True, 'ros_domain': 92, 'transport': 'loopback_only',
                  'execution': 'multiple_real_ROS_nodes_in_one_process',
                  'arrival_person_centre_distance_m': arrival_distance,
                  'maximum_linear_output_mps': max(v for v, _ in robot.velocities),
                  'checks': ['preview_has_no_command_publisher', 'guarded_standoff_arrival',
                             'maximum_10cm_per_second', 'lost_target_stops_without_auto_restart',
                             'changed_id_stops_without_retargeting', 'missing_slam_pose_stops'],
                  'physical_robot_used': False}
        (root/'ros-test-result.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    finally:
        if active is not None: active.zero()
        executor.shutdown(timeout_sec=3); thread.join(timeout=3)
        for node in (active, preview, guard, robot):
            if node is not None: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__': main()

