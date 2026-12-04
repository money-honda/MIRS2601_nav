"""Camera-free following, opt-in motion through the existing independent guard."""
import json
import math
from pathlib import Path
import secrets
import sys
import time
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist, Pose, PoseArray
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray
from pin_navigation import PinNavigation, TransformPending
from pin_nav_core import follow, wrap
from navigation_policy import STALL_TIMEOUT, MAX_GOAL_TIME
from person_target import leg_centres
from person_navigation import CappedPublisher
from lidar_person_tracker import LidarPersonTracker, person_candidates


class LidarFollowNavigation(PinNavigation):
    def __init__(self, config, enable_motion=False):
        super().__init__()
        self.config = config
        self.enable_motion = enable_motion
        self.motion_from_service = False
        self.tracker = LidarPersonTracker(config)
        self.result = self.tracker.last_result
        self.message = 'LiDARの脚候補を表示中。開始操作後に対象を確定します'
        self.plan_goal = None
        self.follow_plan_at = 0.
        self.arm_at = 0.
        self.preview_command = (0., 0.)
        self.matched_stamp = None
        self.follow_status = self.create_publisher(String, '/lidar_follow/status', 10)
        self.candidate_output = self.create_publisher(PoseArray, '/lidar_follow/candidates', 1)
        self.marker_output = self.create_publisher(MarkerArray, '/lidar_follow/markers', 1)
        self.create_service(Trigger, '/lidar_follow/arm', self.on_arm)
        self.create_service(Trigger, '/lidar_follow/stop', self.on_stop)
        self.create_service(Trigger, '/lidar_follow/enable_motion', self.on_enable_motion)

    def destroy_publisher(self, publisher):
        return super().destroy_publisher(publisher.raw if isinstance(publisher, CappedPublisher) else publisher)

    def on_arm(self, request, response):
        try:
            if self.tracker.armed or self.publisher is not None: raise ValueError('先に追従を停止してください')
            if self.count_publishers('/cmd_vel') != 0: raise ValueError('別の走行指令が動いています')
            if self.count_publishers('/scan') != 1: raise ValueError('LiDARの送信元は1つだけにしてください')
            pose = self.ready()
            self.tracker.arm()
            self.result = self.tracker.last_result
            self.arm_at = self.progress_at = time.monotonic()
            self.progress_pose = self.localized_pose or pose
            self.goal = self.plan_goal = None; self.path = []
            self.transform_wait_at = None
            self.matched_stamp = None
            self.state = 'acquiring'; self.message = '正面に一人で立ち、約15cm以上ゆっくり動いてください'
            response.success = True
            response.message = '追従対象を確認中：'+('走行モード' if self.enable_motion else 'プレビューのみ')
        except Exception as error:
            response.success = False; response.message = str(error)
        return response

    def on_stop(self, request, response):
        self.finish('cancelled', '追従を中止しました')
        response.success = True; response.message = '停止しました。再開には開始操作が必要です'
        return response

    def on_enable_motion(self, request, response):
        """Explicit second step: retain a freshly observed preview target."""
        try:
            if self.enable_motion or self.publisher is not None:
                raise ValueError('走行は既に有効です。先に停止してください')
            pose = self.ready()
            self.validate_target_match(allow_holding=True)
            if self.count_publishers('/cmd_vel') != 0:
                raise ValueError('別の走行指令が動いています')
            self.progress_pose = self.localized_pose or pose
            self.progress_at = time.monotonic()
            self.enable_motion = self.motion_from_service = True
            response.success = True
            response.message = '確認済みの同じ対象への低速追従を開始します'
        except Exception as error:
            response.success = False; response.message = str(error)
        return response

    def pause(self, message='距離を保って待機中'):
        if self.publisher is not None and self.finish_at is None:
            PinNavigation.finish(self, 'holding', message)
        else: self.zero()
        self.goal = self.plan_goal = None; self.path = []
        self.preview_command = (0., 0.)
        self.state = 'holding'; self.message = message

    def finish(self, state, message):
        if state == 'arrived' and self.tracker.armed:
            # Arrival at one intermediate following goal is an intentional pause.
            self.tracker.holding = True
            self.pause()
            return
        self.result = self.tracker.stop(message)
        if getattr(self, 'motion_from_service', False):
            self.enable_motion = self.motion_from_service = False
        self.preview_command = (0., 0.)
        self.matched_stamp = None
        if self.publisher is not None:
            PinNavigation.finish(self, state, message)
        else:
            self.zero(); self.state = state; self.message = message
            self.run_id = self.lease = self.plan = None

    def release_finished(self, now):
        if self.publisher is not None and self.finish_at is not None:
            self.zero()
            if now >= self.finish_at:
                self.destroy_publisher(self.publisher); self.publisher = None; self.finish_at = None

    def validate_target(self):
        self.validate_target_match()

    def validate_target_match(self, allow_holding=False):
        now = self.get_clock().now().nanoseconds*1e-9
        states = ('tracking', 'holding') if allow_holding else ('tracking',)
        if (not self.tracker.armed or not self.tracker.track_id or self.result.get('state') not in states or self.matched_stamp is None
                or not -.1 <= now-self.matched_stamp <= self.config.max_scan_age_s):
            raise ValueError('追従対象を最新のスキャンで確認できません')
        if self.count_publishers('/scan') != 1: raise ValueError('LiDARの送信元が変わりました')

    def start_motion(self, pose, now):
        if self.count_publishers('/cmd_vel') != 0: raise ValueError('別の走行指令が動いています')
        raw = super().create_publisher(Twist, '/cmd_vel', 10)
        self.publisher = CappedPublisher(raw, self.config.max_speed_mps, self.validate_target)
        self.finish_at = None
        self.started = now; self.heartbeat_at = now; self.seq = 0
        self.run_id = secrets.token_urlsafe(18); self.lease = None
        self.previous_pose = pose; self.previous_at = now
        self.previous_confirmed_pose = self.localized_pose or pose
        self.wait_at = self.path_wait_at = self.transform_wait_at = None
        self.travel_direction = 1; self.arrival_tolerance = .04
        self.zero()

    def observations(self):
        pose = self.ready()
        if self.count_publishers('/scan') != 1: raise ValueError('LiDARの送信元は1つだけにしてください')
        scan = next((s for s, _ in self.scan_queue if (s.header.stamp.sec, s.header.stamp.nanosec) == self.live_stamp), None)
        if scan is None: raise ValueError('一致するスキャンがありません')
        laser = self.live.laser
        legs = leg_centres(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max,
                           (laser['x'], laser['y'], laser['a']), split_merged_legs=True)
        body = self.live_pose
        return pose, legs, (body['x'], body['y'], body['a']), self.live_stamp[0]+self.live_stamp[1]*1e-9

    def update_progress(self, pose, now):
        confirmed = self.localized_pose or pose
        old = self.progress_pose
        if math.hypot(confirmed['x']-old['x'], confirmed['y']-old['y']) > .04 or abs(wrap(confirmed['a']-old['a'])) > .08:
            self.progress_pose = confirmed; self.progress_at = now

    def follow_tick(self):
        now = time.monotonic()
        self.release_finished(now)
        pose, legs, body, stamp = self.observations()
        self.transform_wait_at = None
        candidates = person_candidates(legs, body, self.config)
        if not self.tracker.armed:
            # Keep displaying candidates, without selecting or issuing commands.
            if self.state == 'idle': self.message = 'LiDARの脚候補を表示中。開始操作後に対象を確定します'
            return candidates
        if now-self.arm_at > MAX_GOAL_TIME: raise ValueError('追従時間の上限20分に達しました')
        acquisition_timeout = 15 if self.enable_motion else 60
        if self.tracker.track_id is None and now-self.arm_at > acquisition_timeout:
            raise ValueError(f'{acquisition_timeout}秒以内に追従対象を確定できませんでした')
        self.result = self.tracker.update(legs, stamp, body, self.get_clock().now().nanoseconds*1e-9)
        state = self.result['state']
        if state == 'stopped':
            self.finish('error', self.result['reason']); return candidates
        if state in ('waiting_target', 'acquiring', 'waiting_visibility'):
            self.zero(); self.preview_command = (0., 0.)
            self.matched_stamp = None
            self.state = state
            self.message = '両脚が見えるのを待っています（停止中）' if state == 'waiting_visibility' else self.result['reason']
            return candidates
        self.matched_stamp = stamp
        if state == 'holding':
            self.pause()
            # Intentional waiting at the following distance is not inability to move.
            self.progress_at = now; self.progress_pose = self.localized_pose or pose
            return candidates
        self.update_progress(pose, now)
        if now-self.progress_at >= STALL_TIMEOUT: raise ValueError('2分間移動できないため強制停止しました')
        goal = self.result['goal']
        if self.plan_goal is None or math.dist(goal, self.plan_goal) > .08:
            # A clear direct path can follow a moving goal without stopping at
            # every target update. Independent live footprint checks still run.
            if self.grid.segment((pose['x'], pose['y']), goal):
                self.goal = self.plan_goal = goal
                self.path = [[pose['x'], pose['y']], list(goal)]; self.index = 1
            else:
                self.zero(); self.preview_command = (0., 0.)
                if now-self.follow_plan_at < .5: return candidates
                self.follow_plan_at = now
                self.grid = self.make_grid(pose, goal)
                try: path = self.grid.plan((pose['x'], pose['y']), goal, time_budget=.1)
                except ValueError:
                    self.state = 'waiting_path'; self.message = '対象までの経路を確認中'; return candidates
                self.goal = self.plan_goal = goal; self.path = path; self.index = 1
                return candidates  # New sensor check before departure after search.
        if self.enable_motion:
            if self.publisher is not None and self.finish_at is not None: return candidates
            if self.publisher is None: self.start_motion(pose, now)
            self.heartbeat_at = now  # Only refreshed after a valid LiDAR target match.
            PinNavigation.control(self)
            if self.publisher is not None: self.command_speed = self.publisher.last[0]
        else:
            self.grid = self.make_grid(pose, self.goal)
            try:
                linear, angular, self.index, _ = follow(pose, self.path, self.index, self.grid, self.config.max_speed_mps, 1, .04)
            except ValueError:
                self.preview_command = (0., 0.)
                self.state = 'waiting_path'; self.message = '対象までの経路を確認中。対象の追跡は継続します'
                self.plan_goal = None
                return candidates
            ok, reason = self.motion_allowed(linear, angular, pose)
            self.preview_command = (linear, angular) if ok else (0., 0.)
            self.state = 'preview' if ok else 'waiting_obstacle'
            self.message = '追従先を表示中。移動指令は送信していません' if ok else reason
        return candidates

    def publish_view(self, candidates):
        stamp = self.get_clock().now().to_msg()
        poses = PoseArray(); poses.header.frame_id = 'map'; poses.header.stamp = stamp
        markers = MarkerArray()
        clear = Marker(); clear.action = Marker.DELETEALL; markers.markers.append(clear)
        for i, candidate in enumerate(candidates):
            p = Pose(); p.position.x, p.position.y = candidate['map']; p.orientation.w = 1.; poses.poses.append(p)
            marker = Marker(); marker.header = poses.header; marker.ns = 'lidar_candidates'; marker.id = i
            marker.type = Marker.CYLINDER; marker.action = Marker.ADD; marker.pose = p
            marker.scale.x = marker.scale.y = .25; marker.scale.z = .08
            marker.color.r = 1.; marker.color.g = .7; marker.color.a = .7
            marker.lifetime.nanosec = 500000000; markers.markers.append(marker)
        if self.tracker.armed and self.result.get('target_map') is not None:
            marker = Marker(); marker.header = poses.header; marker.ns = 'lidar_target'; marker.id = 0
            marker.type = Marker.SPHERE; marker.action = Marker.ADD
            marker.pose.position.x, marker.pose.position.y = self.result['target_map']; marker.pose.orientation.w = 1.
            marker.scale.x = marker.scale.y = marker.scale.z = .30
            marker.color.g = 1.; marker.color.a = 1.; marker.lifetime.nanosec = 500000000
            markers.markers.append(marker)
        self.candidate_output.publish(poses); self.marker_output.publish(markers)

    def tick(self):
        if not hasattr(self, 'tracker'): return
        candidates = []
        began = time.monotonic()
        try:
            candidates = self.follow_tick()
        except TransformPending as error:
            self.zero(); self.preview_command = (0., 0.)
            if self.tracker.armed:
                if self.transform_wait_at is None: self.transform_wait_at = began
                if began-self.transform_wait_at > .5: self.finish('error', str(error))
                else: self.state = 'waiting_transform'; self.message = str(error)
            else: self.message = str(error)
        except Exception as error:
            if self.tracker.armed: self.finish('error', str(error))
            else: self.message = str(error)
        self.publish_view(candidates)
        command = self.publisher.last if self.publisher is not None else (0., 0.)
        message = String()
        message.data = json.dumps({'mode': 'lidar_only_follow', 'state': self.state, 'message': self.message,
                                  'armed': self.tracker.armed, 'motion_enabled': self.enable_motion,
                                  'track_id': self.tracker.track_id, 'target': self.result,
                                  'candidates': candidates, 'goal': self.goal, 'path': self.path,
                                  'requested_linear_mps': command[0], 'requested_angular_rps': command[1],
                                  'preview_linear_mps': self.preview_command[0], 'preview_angular_rps': self.preview_command[1],
                                  'map_fresh': self.map is not None and time.monotonic()-self.map_at < 5.,
                                  'guard_fresh': self.guard is not None and time.monotonic()-self.guard_at < .5,
                                  'scan_age_s': time.monotonic()-self.scan_at,
                                  'slam_pose_age_s': time.monotonic()-self.slam_pose_at,
                                  'tick_duration_s': time.monotonic()-began, 'updated_at': time.time()}, allow_nan=False)
        self.follow_status.publish(message)


def main(config, enable_motion=False):
    rclpy.init(args=['--ros-args', '-r', '__node:=lidar_person_follow'])
    node = None
    try:
        node = LidarFollowNavigation(config, enable_motion)
        node.get_logger().info('LiDAR-only following: '+('motion opt-in' if enable_motion else 'preview only'))
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException): pass
    finally:
        if node is not None:
            if rclpy.ok(): node.zero()
            node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
