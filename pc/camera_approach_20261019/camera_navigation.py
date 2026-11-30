"""Opt-in person approach using the deployed map/TF/policy-7 stop checks.

Default mode creates NO /cmd_vel publisher. No HTTP control, camera execution,
SSH connection or firmware update occurs here. Arm/stop are separate services.
"""
import json
import math
from pathlib import Path
import secrets
import sys
import time
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger
from rclpy.executors import ExternalShutdownException
from tf2_ros import TransformException
from pin_navigation import PinNavigation, TransformPending, planar_pose
from pin_nav_core import follow
from navigation_policy import ramp_speed, STALL_TIMEOUT, MAX_GOAL_TIME
from person_approach.person_target import CameraTarget, TargetTracker, leg_centres


class CappedPublisher:
    def __init__(self, raw, speed, validate=None):
        self.raw, self.speed, self.validate = raw, speed, validate
        self.last = (0., 0.)

    def publish(self, message):
        if not all(math.isfinite(v) for v in (message.linear.x, message.angular.z)):
            raise ValueError('Nonfinite motion command')
        if self.validate is not None and (abs(message.linear.x) > 1e-6 or abs(message.angular.z) > 1e-6):
            self.validate()
        bounded = Twist()
        bounded.linear.x = max(0., min(self.speed, message.linear.x))
        bounded.angular.z = max(-.25, min(.25, message.angular.z))
        self.last = (bounded.linear.x, bounded.angular.z)
        self.raw.publish(bounded)

    def get_subscription_count(self):
        return self.raw.get_subscription_count()


class CameraApproachNavigation(PinNavigation):
    def __init__(self, config, enable_motion=False):
        if enable_motion and not config.calibrated:
            raise ValueError('Measure camera calibration before enabling motion')
        super().__init__()
        self.person_config = config
        self.enable_motion = enable_motion
        self.tracker = TargetTracker(config)
        self.camera_target = None
        self.camera_sequences = {}
        self.arm_at = None
        self.target_decision = {'state': 'idle', 'reason': 'not_armed', 'goal': None}
        self.preview_command = (0., 0.)
        self.plan_goal = None
        self.person_plan_at = 0.
        self.last_stop_details = None
        self.person_status = self.create_publisher(String, '/person_approach/status', 10)
        self.create_subscription(String, '/person_target', self.on_target, 1)
        self.create_service(Trigger, '/person_approach/arm', self.on_arm)
        self.create_service(Trigger, '/person_approach/stop', self.on_stop)
        self.create_service(Trigger, '/person_approach/enable_motion', self.on_enable_motion)
        self.last_pair = None
        self.motion_deadline = None

    def on_enable_motion(self, request, response):
        try:
            if not self.person_config.calibrated:
                raise ValueError('Camera calibration has not been measured')
            if self.enable_motion or self.publisher is not None:
                raise ValueError('Motion is already enabled')
            if not self.tracker.armed or self.tracker.locked_id is None or self.state != 'preview':
                raise ValueError('Confirm the locked target and clear path in preview first')
            self.validate_motion_target()
            pose=self.ready()
            self.paired_observation()
            if self.count_publishers('/cmd_vel') != 0:
                raise ValueError('Another motion command is active')
            self.enable_motion=True
            self.motion_deadline=time.monotonic()+30.
            self.progress_pose=self.localized_pose or pose
            self.progress_at=time.monotonic()
            response.success=True;response.message='Explicit approach enabled; maximum 0.10 m/s'
        except (ValueError,TransformPending) as error:
            response.success=False;response.message=str(error)
        return response

    def paired_observation(self):
        """Pair with the original image exposure, never the HTTP poll/display time."""
        if self.camera_target is None:raise ValueError('No camera target')
        clock=self.get_clock().now().nanoseconds*1e-9
        self.camera_target.valid(clock,self.person_config)
        candidates=[]
        for scan,received in self.scan_queue:
            stamp=scan.header.stamp.sec+scan.header.stamp.nanosec*1e-9
            skew=abs(stamp-self.camera_target.stamp)
            if time.monotonic()-received>.5 or not -.1<=clock-stamp<=self.person_config.max_scan_age_s:
                continue
            if skew<=self.person_config.max_pair_skew_s:candidates.append((skew,stamp,scan))
        for skew,stamp,scan in sorted(candidates,key=lambda item:item[:2]):
            try:
                when=rclpy.time.Time.from_msg(scan.header.stamp)
                laser=planar_pose(self.buffer.lookup_transform('base_link',scan.header.frame_id,when).transform)
                body=planar_pose(self.buffer.lookup_transform('map','base_link',when).transform)
            except TransformException:continue
            legs=leg_centres(scan.ranges,scan.angle_min,scan.angle_increment,scan.range_min,scan.range_max,
                             (laser['x'],laser['y'],laser['a']),split_merged_legs=True)
            self.last_pair={'skew_s':skew,'scan_age_s':clock-stamp,'leg_candidates':len(legs)}
            return legs,stamp,body
        raise TransformPending('画像と同じ時刻のスキャン・位置情報を待っています')

    def destroy_publisher(self, publisher):
        return super().destroy_publisher(publisher.raw if isinstance(publisher, CappedPublisher) else publisher)

    def on_target(self, message):
        try:
            if len(message.data) > 8192: raise ValueError('Camera packet is too large')
            target = CameraTarget.parse(json.loads(message.data))
            old = self.camera_sequences.get(target.source, -1)
            if target.seq <= old: return
            if len(self.camera_sequences) > 8: self.camera_sequences.clear()
            self.camera_sequences[target.source] = target.seq
            self.camera_target = target
        except (ValueError, KeyError, TypeError) as error:
            self.camera_target = None
            if self.tracker.armed: self.finish('error', '人物情報を確認できないため停止：'+str(error))

    def on_arm(self, request, response):
        try:
            if self.tracker.armed or self.publisher is not None:
                raise ValueError('Stop the current operation first')
            if self.enable_motion and not self.person_config.calibrated:
                raise ValueError('Camera calibration has not been measured')
            if self.count_publishers('/cmd_vel') != 0:
                raise ValueError('Another motion command is active')
            if self.camera_target is None: raise ValueError('No camera target packet')
            self.camera_target.valid(self.get_clock().now().nanoseconds*1e-9, self.person_config)
            self.ready()
            self.tracker.arm()
            self.arm_at = self.started = time.monotonic()
            self.progress_at = self.started
            self.progress_pose = self.localized_pose or self.pose
            self.plan_goal = None
            self.goal = None
            self.person_plan_at = 0.
            self.state = 'acquiring'; self.message = 'こちらを向く同じ人物を確認しています'
            response.success = True
            response.message = 'Armed: '+('motion enabled' if self.enable_motion else 'preview only, no motion publisher')
        except (ValueError, TransformPending) as error:
            response.success = False; response.message = str(error)
        return response

    def on_stop(self, request, response):
        self.finish('cancelled', '人物への接近を中止しました')
        response.success = True; response.message = 'Stopped; arm again to select a person'
        return response

    def finish(self, state, message):
        self.enable_motion = False
        self.motion_deadline = None
        if state == 'error':
            self.last_stop_details = {
                'camera_age_s': self.get_clock().now().nanoseconds*1e-9-self.camera_target.stamp if self.camera_target else None,
                'tick_duration_s': time.monotonic()-getattr(self, '_tick_started', time.monotonic()),
            }
        self.tracker.stop(message)
        self.preview_command = (0., 0.)
        if self.publisher is not None:
            super().finish(state, message)
        else:
            self.zero(); self.state = state; self.message = message
            self.plan = None; self.run_id = self.lease = None

    def start_navigation(self, pose, now):
        if self.count_publishers('/cmd_vel') != 0:
            raise ValueError('Another motion command is active')
        raw = super().create_publisher(Twist, '/cmd_vel', 10)
        self.publisher = CappedPublisher(raw, self.person_config.max_approach_speed_mps, self.validate_motion_target)
        self.finish_at = None
        self.started = now
        self.heartbeat_at = now; self.seq = 0
        self.run_id = secrets.token_urlsafe(18); self.lease = None
        self.previous_pose = pose; self.previous_at = now
        self.previous_confirmed_pose = self.localized_pose or pose
        self.progress_pose = self.previous_confirmed_pose; self.progress_at = now
        self.wait_at = self.path_wait_at = None
        self.transform_wait_at = None
        self.travel_direction = 1
        self.arrival_tolerance = .10
        self.zero()

    def validate_motion_target(self):
        if not self.tracker.armed or self.camera_target is None:
            raise ValueError('Target is no longer armed')
        self.camera_target.valid(self.get_clock().now().nanoseconds*1e-9, self.person_config)
        if self.camera_target.person_id != self.tracker.locked_id or self.camera_target.source != self.tracker.source:
            raise ValueError('Locked target changed before output')

    def person_tick(self):
        now = time.monotonic()
        if not self.tracker.armed:
            if self.publisher is not None:
                self.zero()
                if self.finish_at is not None and now >= self.finish_at:
                    self.destroy_publisher(self.publisher); self.publisher = None; self.finish_at = None
            return
        if self.enable_motion and self.motion_deadline is not None and now>=self.motion_deadline:
            raise ValueError('接近の30秒制限に達したため停止しました')
        if now-self.arm_at > MAX_GOAL_TIME:
            raise ValueError('人物への接近時間の上限に達しました')
        if now-self.progress_at >= STALL_TIMEOUT:
            raise ValueError('2分間移動できないため強制停止しました')
        if self.tracker.locked_id is None and now-self.arm_at > 10:
            raise ValueError('対象者を10秒以内に確定できませんでした')
        if self.camera_target is None:
            raise ValueError('人物情報がありません')
        # Invalidation of camera data is independent of (possibly waiting) TF.
        clock = self.get_clock().now().nanoseconds*1e-9
        self.camera_target.valid(clock, self.person_config)
        try:
            pose = self.ready()
        except TransformPending:
            if self.transform_wait_at is None: self.transform_wait_at = now
            self.zero(); self.preview_command = (0., 0.)
            self.state = 'waiting_transform'; self.message = 'スキャンと位置情報の更新を待っています'
            if now-self.transform_wait_at > .5:
                raise ValueError('スキャンに対応する位置情報が届かないため停止しました')
            return
        self.transform_wait_at = None
        if self.count_publishers('/person_target') != 1:
            raise ValueError('人物情報の送信元は1つだけにしてください')
        if self.enable_motion and self.publisher is None and self.count_publishers('/cmd_vel') != 0:
            raise ValueError('別の走行コマンドが動いています')
        legs,stamp,body = self.paired_observation()
        result = self.tracker.update(self.camera_target, legs,
                                     stamp,
                                     (body['x'], body['y'], body['a']), clock)
        self.target_decision = result
        if result['state'] in ('stopped', 'arrived'):
            self.finish('arrived' if result['state'] == 'arrived' else 'error', result['reason']); return
        if result['goal'] is None:
            self.zero(); self.preview_command = (0., 0.)
            self.state = result['state']; self.message = result['reason']; return
        goal = result['goal']
        moved = self.plan_goal is None or math.dist(goal, self.plan_goal) > .15
        if moved:
            # Do not continue towards an old goal while a new target path is calculated.
            self.zero(); self.preview_command = (0., 0.)
            if now-self.person_plan_at < .5: return
            self.person_plan_at = now
            self.grid = self.make_grid(pose, goal)
            try:
                path = self.grid.plan((pose['x'], pose['y']), goal, time_budget=.1)
            except ValueError:
                self.state = 'waiting_path'; self.message = '対象者の手前まで通れる経路を確認中'; return
            self.goal = self.plan_goal = goal
            self.path = path; self.index = 1
            self.state = 'planned'; self.message = '対象者の手前までの経路を確認しました'
            return  # Recheck all observations in the next tick, even after a quick search.
        if self.enable_motion:
            if self.publisher is None: self.start_navigation(pose, now)
            # In person mode the fresh, confirmed target is the live input lease.
            # The HTTP/browser heartbeat belongs to pin mode and is not used here.
            self.heartbeat_at = now
            super().control()
            if self.publisher is not None:
                self.command_speed = self.publisher.last[0]
        else:
            self.grid = self.make_grid(pose, self.goal)
            linear, angular, self.index, arrived = follow(pose, self.path, self.index, self.grid,
                                                          self.person_config.max_approach_speed_mps, 1, .10)
            allowed, reason = self.motion_allowed(linear, angular, pose)
            self.preview_command = (linear, angular) if allowed else (0., 0.)
            self.state = 'preview' if allowed else 'waiting_obstacle'
            self.message = '移動指令は送信していません' if allowed else reason
            confirmed = self.localized_pose or pose
            if math.hypot(confirmed['x']-self.progress_pose['x'], confirmed['y']-self.progress_pose['y']) > .04 or abs(confirmed['a']-self.progress_pose['a']) > .08:
                self.progress_pose = confirmed; self.progress_at = now

    def tick(self):
        # Called by the base class timer; no executor is spun until init completes.
        if not hasattr(self, 'tracker'): return
        self._tick_started = time.monotonic()
        if not hasattr(self, '_first_tick_seen'):
            self._first_tick_seen = True
            self.get_logger().info('Person approach timer is running')
        try:
            self.person_tick()
        except Exception as error:
            self.finish('error', str(error))
        command = self.publisher.last if self.publisher is not None else (0., 0.)
        message = String()
        message.data = json.dumps({'state': self.state, 'message': self.message,
                                   'armed': self.tracker.armed, 'motion_enabled': self.enable_motion,
                                   'calibrated': self.person_config.calibrated,
                                   'map_fresh': self.map is not None and time.monotonic()-self.map_at < 5.,
                                   'guard_fresh': self.guard is not None and time.monotonic()-self.guard_at < .5,
                                   'camera_received': self.camera_target is not None,
                                   'camera_age_s': self.get_clock().now().nanoseconds*1e-9-self.camera_target.stamp if self.camera_target else None,
                                   'slam_pose_age_s': time.monotonic()-self.slam_pose_at,
                                   'last_stop_details': self.last_stop_details,
                                   'camera_scan_pair': self.last_pair,
                                   'person_id': self.tracker.locked_id, 'target': self.target_decision,
                                   'path': self.path, 'goal': self.goal,
                                   'requested_linear_mps': command[0], 'requested_angular_rps': command[1],
                                   'preview_linear_mps': self.preview_command[0], 'preview_angular_rps': self.preview_command[1],
                                   'updated_at': time.time()}, allow_nan=False)
        self.person_status.publish(message)


def main(config, enable_motion=False):
    # Reuse deployed safety modules without replacing the existing pin gateway.
    rclpy.init(args=['--ros-args', '-r', '__node:=person_approach'])
    node = None
    try:
        node = CameraApproachNavigation(config, enable_motion)
        node.get_logger().info('Person approach ready: '+('motion opt-in' if enable_motion else 'preview only'))
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok(): node.zero()
            node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__=='__main__':
    import argparse
    from person_approach.person_target import Configuration
    parser=argparse.ArgumentParser()
    parser.add_argument('--config',type=Path,default=Path(__file__).with_name('config.json'))
    args=parser.parse_args()
    main(Configuration.load(args.config))
