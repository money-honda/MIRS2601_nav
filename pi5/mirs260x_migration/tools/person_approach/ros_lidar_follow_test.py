"""Camera-free, loopback domain92: real follower/guard with synthetic robot."""
import json
import math
from pathlib import Path
import sys
import threading
import time
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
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
from front_obstacle_stop import FrontStop
from lidar_follow_navigation import LidarFollowNavigation
from lidar_person_tracker import LidarConfiguration
from synthetic_scene import laser_ranges


class Robot(Node):
    def __init__(self):
        super().__init__('synthetic_lidar_follower_robot')
        self.x = self.y = self.a = 0.
        self.person = [2., -.2]; self.visible = True; self.scans = True
        self.static_furniture = True
        self.step_until = self.walk_until = 0.
        self.command = Twist(); self.command_at = 0.; self.velocities = []; self.status = {}
        self.scan = self.create_publisher(LaserScan, '/scan', 10)
        self.diag = self.create_publisher(Float64MultiArray, '/rc_debug', 10)
        self.pose = self.create_publisher(PoseWithCovarianceStamped, '/pose', 10)
        q = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map = self.create_publisher(OccupancyGrid, '/map_dynamic', q)
        self.create_subscription(Twist, '/cmd_vel_safe', self.on_command, 10)
        self.create_subscription(String, '/lidar_follow/status', lambda m:setattr(self, 'status', json.loads(m.data)), 10)
        self.tf = TransformBroadcaster(self); self.static = StaticTransformBroadcaster(self)
        t = TransformStamped(); t.header.frame_id = 'base_link'; t.child_frame_id = 'laser'
        t.header.stamp = self.get_clock().now().to_msg(); t.transform.rotation.w = 1.; self.static.sendTransform(t)
        self.last = time.monotonic(); self.map_at = 0.
        self.create_timer(.05, self.tick)

    def on_command(self, message):
        self.command = message; self.command_at = time.monotonic()
        self.velocities.append((message.linear.x, message.angular.z))

    def tick(self):
        now = time.monotonic(); dt = min(.1, now-self.last); self.last = now
        if now < self.step_until: self.person[1] += .25*dt
        if now < self.walk_until: self.person[0] += .07*dt
        if now-self.command_at < .3:
            self.x += self.command.linear.x*math.cos(self.a)*dt
            self.y += self.command.linear.x*math.sin(self.a)*dt
            self.a += self.command.angular.z*dt
        stamp = self.get_clock().now().to_msg()
        t = TransformStamped(); t.header.frame_id = 'map'; t.child_frame_id = 'base_link'
        t.header.stamp = rclpy.time.Time(nanoseconds=stamp.sec*10**9+stamp.nanosec-1000000).to_msg()
        t.transform.translation.x = self.x; t.transform.translation.y = self.y
        t.transform.rotation.z = math.sin(self.a/2); t.transform.rotation.w = math.cos(self.a/2); self.tf.sendTransform(t)
        if self.scans:
            scan = LaserScan(); scan.header.stamp = stamp; scan.header.frame_id = 'laser'
            scan.angle_min = -math.pi; scan.angle_increment = 2*math.pi/1080
            scan.range_min = .05; scan.range_max = 20.
            people = (self.person,) if self.visible else ()
            if self.static_furniture: people += ((2.8, .9),)
            scan.ranges = laser_ranges(people, (self.x, self.y, self.a))
            self.scan.publish(scan)
        diag = Float64MultiArray(); diag.data = [0.]*12; self.diag.publish(diag)
        p = PoseWithCovarianceStamped(); p.header.frame_id = 'map'; p.header.stamp = stamp
        p.pose.pose.position.x = self.x; p.pose.pose.position.y = self.y
        p.pose.pose.orientation.z = math.sin(self.a/2); p.pose.pose.orientation.w = math.cos(self.a/2); self.pose.publish(p)
        if now-self.map_at > 1.:
            self.map_at = now
            m = OccupancyGrid(); m.header.stamp = stamp; m.header.frame_id = 'map'
            m.info.width = m.info.height = 200; m.info.resolution = .05
            m.info.origin.position.x = m.info.origin.position.y = -5.; m.info.origin.orientation.w = 1.
            m.data = [0]*40000; self.map.publish(m)


def wait(predicate, robot, seconds=15.):
    end = time.monotonic()+seconds
    while time.monotonic() < end:
        if predicate(): return
        if robot.status.get('state') == 'error': raise AssertionError(robot.status)
        time.sleep(.05)
    raise AssertionError(robot.status)


def service(robot, name):
    client = robot.create_client(Trigger, '/lidar_follow/'+name)
    try:
        assert client.wait_for_service(timeout_sec=8), name
        future = client.call_async(Trigger.Request())
        end = time.monotonic()+8
        while not future.done() and time.monotonic() < end: time.sleep(.025)
        assert future.done(), name
        reply = future.result(); assert reply.success, reply.message
    finally: robot.destroy_client(client)


def select_person(robot):
    robot.visible = True
    robot.person = [robot.x+2., robot.y-.2]
    time.sleep(.3)
    requested_at = time.time()
    service(robot, 'arm')
    # The service response can precede the next status publication. Do not
    # mistake the previous session's terminal error for a new arm failure.
    deadline = time.monotonic()+3.
    while time.monotonic() < deadline:
        if robot.status.get('updated_at', 0.) >= requested_at:
            assert robot.status.get('armed'), robot.status
            assert robot.status.get('track_id') is None, robot.status
            break
        time.sleep(.025)
    else:
        raise AssertionError('No fresh status after arm: '+repr(robot.status))
    robot.step_until = time.monotonic()+1.5


def main():
    rclpy.init(); robot = Robot(); guard = FrontStop()
    preview = LidarFollowNavigation(LidarConfiguration())
    executor = SingleThreadedExecutor()
    for node in (robot, guard, preview): executor.add_node(node)
    stop_spin = threading.Event(); spin_errors = []
    def spin():
        try:
            while not stop_spin.is_set(): executor.spin_once(timeout_sec=.05)
        except Exception as error: spin_errors.append(error)
    thread = threading.Thread(target=spin, daemon=True); thread.start()
    active = None; checks = []
    try:
        wait(lambda:robot.status.get('map_fresh') and robot.status.get('guard_fresh') and robot.status.get('slam_pose_age_s',99) < .5, robot)
        assert robot.count_publishers('/person_target') == robot.count_subscribers('/person_target') == 0
        # Static pair is deliberately not selected.
        service(robot, 'arm'); time.sleep(1.3)
        assert robot.status.get('track_id') is None and robot.count_publishers('/cmd_vel') == 0
        robot.step_until = time.monotonic()+1.5
        wait(lambda:robot.status.get('state') == 'preview', robot)
        assert robot.count_publishers('/cmd_vel') == 0 and math.hypot(robot.x, robot.y) < .001
        checks.append('no_camera_static_furniture_ignored_moving_pair_preview_has_no_motion_publisher')
        print('PASS domain92: no camera; static furniture ignored; one moving pair preview; no motion publisher', flush=True)
        preview_id = robot.status['track_id']
        robot.static_furniture = False
        service(robot, 'enable_motion')
        wait(lambda:robot.command.linear.x > .02, robot)
        assert robot.status['track_id'] == preview_id and robot.status['motion_enabled']
        service(robot, 'stop')
        wait(lambda:not robot.status.get('armed') and not robot.status.get('motion_enabled') and robot.count_publishers('/cmd_vel') == 0, robot)
        assert abs(robot.command.linear.x)+abs(robot.command.angular.z) < 1e-6
        checks.append('explicit_enable_retains_preview_track_and_stop_returns_to_nonmotion_preview')
        print('PASS domain92: explicit enable retains preview target; stop returns to preview', flush=True)
        service(robot, 'stop'); executor.remove_node(preview); preview.destroy_node(); preview = None
        robot.static_furniture = False
        robot.status = {}; active = LidarFollowNavigation(LidarConfiguration(), enable_motion=True); executor.add_node(active)
        wait(lambda:robot.status.get('motion_enabled') and robot.status.get('map_fresh') and robot.status.get('guard_fresh'), robot)
        select_person(robot)
        wait(lambda:robot.command.linear.x > .02, robot)
        visible_track = robot.status['track_id']
        robot.visible = False
        wait(lambda:robot.status.get('state') == 'waiting_visibility', robot, seconds=3.)
        wait(lambda:abs(robot.command.linear.x)+abs(robot.command.angular.z) < 1e-6, robot, seconds=2.)
        assert robot.status['armed'] and robot.status['track_id'] == visible_track
        robot.visible = True
        wait(lambda:robot.command.linear.x > .02, robot)
        assert robot.status['track_id'] == visible_track
        checks.append('brief_leg_occlusion_zeros_motion_and_resumes_only_after_fresh_same_track_match')
        print('PASS domain92: brief leg occlusion zeros guarded motion; fresh pair resumes same ID', flush=True)
        wait(lambda:robot.status.get('state') == 'holding', robot, seconds=28.)
        track_id = robot.status['track_id']
        first_distance = math.dist((robot.x, robot.y), robot.person)
        assert 1. <= first_distance <= 1.25, robot.status
        wait(lambda:robot.count_publishers('/cmd_vel') == 0, robot)
        time.sleep(1.)
        assert robot.status['armed'] and robot.status['track_id'] == track_id
        checks.append('moving_leg_pair_locks_and_holds_one_metre_with_guard')
        print('PASS domain92: raw scan -> leg pair -> fixed track -> guarded approach -> distance hold', flush=True)
        robot.walk_until = time.monotonic()+5.5
        wait(lambda:robot.command.linear.x > .02, robot)
        robot.walk_until = 0.
        wait(lambda:robot.status.get('state') == 'holding', robot, seconds=18.)
        assert robot.status['track_id'] == track_id and robot.status['armed']
        assert any(v > .02 for v, _ in robot.velocities) and all(0 <= v <= .100001 for v, _ in robot.velocities)
        checks.append('same_track_resumes_after_person_moves_away_speed_capped_10cm_per_s')
        print('PASS domain92: same target moves away, following resumes then holds again; <=10cm/s', flush=True)
        robot.visible = False
        end = time.monotonic()+5
        while robot.status.get('state') != 'error' and time.monotonic() < end: time.sleep(.05)
        assert robot.status.get('state') == 'error' and not robot.status['armed'], robot.status
        robot.visible = True; stopped = (robot.x, robot.y); time.sleep(1.)
        assert robot.count_publishers('/cmd_vel') == 0 and math.dist(stopped, (robot.x, robot.y)) < .015
        assert robot.status['track_id'] == track_id
        checks.append('lost_target_stops_and_requires_new_start_no_automatic_replacement')
        print('PASS domain92: target loss disarms; return of leg-shaped object does not restart', flush=True)
        select_person(robot)
        wait(lambda:robot.command.linear.x > .02, robot)
        robot.scans = False
        end = time.monotonic()+5
        while robot.status.get('state') != 'error' and time.monotonic() < end: time.sleep(.05)
        assert robot.status.get('state') == 'error', robot.status
        end = time.monotonic()+4
        while robot.count_publishers('/cmd_vel') and time.monotonic() < end: time.sleep(.05)
        assert robot.count_publishers('/cmd_vel') == 0
        assert abs(robot.command.linear.x)+abs(robot.command.angular.z) < 1e-6
        checks.append('scan_loss_stops_and_releases_velocity_publisher')
        print('PASS domain92: scan loss stops both follower and independent guard', flush=True)
        report = {'passed': True, 'mode': 'lidar_only', 'ros_domain': 92,
                  'execution': 'multiple_real_ROS_nodes_single_process_loopback', 'checks': checks,
                  'first_hold_distance_m': first_distance, 'maximum_linear_output_mps': max(v for v, _ in robot.velocities),
                  'camera_topic_used': False, 'physical_robot_used': False}
    finally:
        if active is not None: active.zero()
        # Finish the last callback before destroying the executor's guards.
        stop_spin.set(); thread.join(timeout=3)
        assert not thread.is_alive(), 'ROS test thread did not finish'
        executor.shutdown(timeout_sec=3)
        for node in (active, preview, guard, robot):
            if node is not None: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        assert not spin_errors, spin_errors
    (Path(__file__).resolve().parent/'ros-lidar-follow-result.json').write_text(json.dumps(report, indent=2), encoding='utf-8')


if __name__ == '__main__': main()
