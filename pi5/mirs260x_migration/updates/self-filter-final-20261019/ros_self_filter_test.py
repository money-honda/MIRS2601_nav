"""Loopback domain92; synthetic posts, real ROS filter and independent guard."""
import json
import math
import os
from pathlib import Path
import threading
import time
from ros_test_transport import configure
configure(92)
ROOT = Path(__file__).resolve().parent
os.environ['MIRS_SELF_FILTER_CONFIG'] = str(ROOT/'self_filter_config.json')
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster
from scan_self_filter import ScanSelfFilter
from self_filter_model import load_model
from front_obstacle_stop import FrontStop


class Scene(Node):
    def __init__(self):
        super().__init__('synthetic_post_scene')
        self.model = load_model(ROOT/'self_filter_config.json')
        self.raw = self.create_publisher(LaserScan, '/scan_raw', 10)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        q = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map_dynamic', q)
        self.guard = {}; self.filtered = []; self.inputs = {}; self.safe = []
        self.create_subscription(String, '/front_stop/status', lambda m:setattr(self, 'guard', json.loads(m.data)), 10)
        self.create_subscription(LaserScan, '/scan', lambda m:self.filtered.append(m), 10)
        self.create_subscription(Twist, '/cmd_vel_safe', lambda m:self.safe.append((m.linear.x,m.angular.z)), 10)
        self.map_free = False; self.obstacle = None; self.scans = True; self.command_enabled = False
        self.static = StaticTransformBroadcaster(self)
        transforms = []
        for parent, child, x, y, a in (('map','base_link',0.,0.,0.), ('base_link','laser',*self.model.laser)):
            t = TransformStamped(); t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = parent; t.child_frame_id = child
            t.transform.translation.x = x; t.transform.translation.y = y
            t.transform.rotation.z = math.sin(a/2); t.transform.rotation.w = math.cos(a/2)
            transforms.append(t)
        self.static.sendTransform(transforms)
        self.create_timer(.05, self.tick)

    def tick(self):
        stamp = self.get_clock().now().to_msg()
        m = OccupancyGrid(); m.header.frame_id = 'map'; m.header.stamp = stamp
        m.info.resolution = .05; m.info.width = m.info.height = 100
        m.info.origin.position.x = m.info.origin.position.y = -2.5; m.info.origin.orientation.w = 1.
        m.data = [0 if self.map_free else -1]*10000; self.map_pub.publish(m)
        command = Twist(); command.linear.x = .1 if self.command_enabled else 0.; self.cmd.publish(command)
        if not self.scans: return
        s = LaserScan(); s.header.frame_id = 'laser'; s.header.stamp = stamp
        s.angle_min = -math.pi; s.angle_increment = 2*math.pi/1080; s.angle_max = s.angle_min+1079*s.angle_increment
        s.range_min = .05; s.range_max = 12.; s.scan_time = .05; s.time_increment = .05/1080
        lx, ly, yaw = self.model.laser
        values = []
        for i in range(1080):
            a = yaw+s.angle_min+i*s.angle_increment; direction = (math.cos(a), math.sin(a))
            hits = [p.ray_entry((lx,ly), direction, 0.) for p in self.model.posts]
            values.append(min((h for h in hits if h is not None), default=6.))
        if self.obstacle:
            x, y = self.obstacle; a = math.atan2(y-ly,x-lx)-yaw
            i = round(((a+math.pi)%(2*math.pi))/s.angle_increment)%1080
            values[i] = math.hypot(x-lx,y-ly)
        s.ranges = values; s.intensities = [float(i) for i in range(1080)]
        self.inputs[(stamp.sec,stamp.nanosec)] = s
        if len(self.inputs)>300: self.inputs.pop(next(iter(self.inputs)))
        self.raw.publish(s)


def wait(predicate, timeout=6.):
    deadline = time.monotonic()+timeout
    while time.monotonic()<deadline:
        if predicate(): return
        time.sleep(.03)
    raise AssertionError('Condition timed out')


def main():
    rclpy.init(); scene = Scene(); filter_node = ScanSelfFilter(ROOT/'self_filter_config.json'); guard = FrontStop()
    executor = SingleThreadedExecutor(); stop_spin = threading.Event(); errors = []
    for n in (scene,filter_node,guard): executor.add_node(n)
    def spin():
        try:
            while not stop_spin.is_set(): executor.spin_once(timeout_sec=.05)
        except Exception as error: errors.append(error)
    thread = threading.Thread(target=spin,daemon=True); thread.start(); checks = []
    try:
        wait(lambda:len(scene.filtered)>5 and scene.guard.get('scan_age_s',99)<.5)
        scene.command_enabled = True
        wait(lambda:scene.guard.get('motion_reason')=='travel_direction_unobserved')
        sample = scene.filtered[-1]; original = scene.inputs[(sample.header.stamp.sec,sample.header.stamp.nanosec)]
        self_mask = sum(math.isnan(v) for v in sample.ranges)
        assert self_mask>10 and self_mask<54, self_mask
        assert sample.header == original.header and sample.intensities == original.intensities
        assert math.isclose(sample.angle_increment,original.angle_increment,rel_tol=1e-6,abs_tol=1e-10) and math.isclose(sample.time_increment,original.time_increment,rel_tol=1e-6,abs_tol=1e-10)
        assert scene.guard['policy_version']==6
        assert scene.guard['motion_reason']=='travel_direction_unobserved', scene.guard
        assert not scene.guard['allowed'] and all(abs(v)+abs(w)<1e-6 for v,w in scene.safe)
        checks.append('post_only_returns_masked_metadata_preserved_unknown_shadow_stops')
        print('PASS domain92: post masking preserves metadata; unknown shadow stops',flush=True)
        scene.map_free = True
        wait(lambda:scene.guard.get('allowed') and scene.safe[-1][0]>.02)
        checks.append('separately_observed_free_map_can_corroborate_bounded_shadow')
        print('PASS domain92: independently observed free map corroborates bounded shadow',flush=True)
        scene.obstacle = (.4,0.)
        wait(lambda:not scene.guard.get('allowed') and scene.safe[-1]==(0.,0.))
        assert scene.guard['motion_reason']=='front_obstacle',scene.guard
        scene.obstacle = (.2,.14)
        wait(lambda:scene.guard.get('motion_reason')=='body_obstacle')
        checks.append('foreground_and_near_post_obstacles_remain_and_stop_guard')
        print('PASS domain92: foreground and near-post obstacles still stop',flush=True)
        scene.obstacle = None
        wait(lambda:scene.guard.get('allowed') and scene.safe[-1][0]>.02)
        scene.scans = False
        wait(lambda:scene.guard.get('latched') and scene.safe[-1]==(0.,0.))
        checks.append('raw_scan_loss_stops_guard_without_unfiltered_passthrough')
        print('PASS domain92: raw-scan loss stops guard',flush=True)
        report = {'passed':True,'domain':92,'physical_robot_used':False,'checks':checks,'masked_samples':self_mask}
    finally:
        stop_spin.set();thread.join(timeout=3);assert not thread.is_alive()
        executor.shutdown(timeout_sec=3)
        for n in (scene,filter_node,guard):n.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        assert not errors,errors
    (ROOT/'ros-self-filter-result.json').write_text(json.dumps(report,indent=2))


if __name__ == '__main__':main()
