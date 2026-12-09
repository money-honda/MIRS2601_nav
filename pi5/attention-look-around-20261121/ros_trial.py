"""Use the existing LiDAR controller and stop guard after attention qualifies."""
import json
import math
import os
import struct
import subprocess
from queue import Empty, Full, Queue
import sys
import threading
import time
import wave
from types import SimpleNamespace

from attention import Attention, HOLD_SECONDS, MAX_AGE, LookAround, Observation

TARGET_GRACE_SECONDS = 10.0
STRESS_HOLD_SECONDS = 1.0  # gaze total still needed once this face's stress verdict is in (else HOLD_SECONDS)


VERDICT_AGE = 10.
PERSON_HOLD = 5.  # same as camera_entry.LOST_SECONDS
MISMATCH_SECONDS = 3.  # LiDAR/camera position disagreement must persist this long to stop (1.0 before H4, 2.0 in H4 06da0ff)
MISMATCH_DEG = 15.  # allowed direction gap (base_link) between the LiDAR track and the camera face placed at the LiDAR range
MOTOR_CHECK = True  # H4 bench run, wheels lifted (user, 2026-12-09): the trial skips its own obstacle stops so the
# motors can be watched, and it also runs with the body guard's obstacle stop OFF (motion_settings.py).
# Set False (and the guard back ON) before driving on the floor.
HD_NO_STOP = True  # HD branch, bench run (user, 2026-12-09): every stop of the attempt is printed as
# [停止エラー(無視)] and driving goes on; a latched body guard is reset automatically. Never on the floor.
STOP_LOG_SECONDS = 2.  # the same ignored error is printed at most this often
NEAR_STOP_ONLY = True  # H4 field run: only LiDAR near stops; no camera/LiDAR agreement or unobserved-space checks
TURN_SETTLE_SECONDS = .4  # images captured before this long after a turn output are not compared (.15 before H4)
# Settings the running guard services read too (each loads its .json beside its own file). They are taken
# from the runtime folder, so on-site tuning there applies to this trial as well; all other code comes from the repo.
# robot_geometry: front_obstacle_stop checks its GEOMETRY_SETTINGS_ID, so the trial must use the guard's copy.
SHARED_MODULES = ('motion_settings', 'robot_shape_settings', 'robot_geometry', 'self_filter_model', 'encoder_runtime')
WAIT_SECONDS = 3.  # stopped, waiting for a transient obstacle/unobserved frame to clear before giving up
RESTART_SECONDS = 10.  # pause after a finished attempt before the next search (also expires old verdicts)


LOW_TONE = '/tmp/mirs_lost_tone.wav'


def low_tone():
    """A 300 Hz tone after 0.4 s of lead-in silence (short sounds lose their start on the idle LAN sink)."""
    if not os.path.exists(LOW_TONE):
        rate = 48000
        frames = bytearray(rate * 4 * 4 // 10)
        for i in range(rate * 6 // 10):
            sample = int(16000 * math.sin(2 * math.pi * 300 * i / rate) * min(1, (rate * 6 // 10 - i) / 2400))
            frames += struct.pack('<hh', sample, sample)
        with wave.open(LOW_TONE, 'wb') as out:
            out.setnchannels(2)
            out.setsampwidth(2)
            out.setframerate(rate)
            out.writeframes(bytes(frames))
    return LOW_TONE


def chime(times=1, low=False):
    """Sound on the Pi 4 speaker (LAN sink, SETUP.README.md): once = person recognized, twice = arrived,
    low tone = recognition lost. Never blocks."""
    play = 'paplay -d mirs_pi4 /usr/share/sounds/freedesktop/stereo/complete.oga'
    try:
        if low:
            play = f'paplay -d mirs_pi4 {low_tone()}'
        subprocess.Popen(['sh', '-c', ';'.join([play] * times)], stdin=subprocess.DEVNULL)
    except OSError as exc:
        print(f'認識音を鳴らせません: {exc}', flush=True)


def near_stop_only(live):
    """H4 field run (user, 2026-12-08: ignore safety except the LiDAR near stop): the trial's scan check keeps
    only motion_clear (stop circle and near returns); the unobserved-direction and swept-body checks are skipped.
    The running front_obstacle_stop still applies. Set NEAR_STOP_ONLY = False to restore."""
    from robot_geometry import motion_clear
    live.allows = lambda linear, angular, known_free=None, post_gap_free=None: motion_clear(
        live.points, linear, angular, live.geometry)


def post_shadow_counts_as_seen(live):
    """H4 loosening, this trial only: a travel-side sample hidden by the robot's own frame post counts as seen.
    ponytail: an object standing exactly in a post's shadow within ~0.5 m is not caught by this check; the
    visible-point checks in allows() and the running front_obstacle_stop still apply. Remove this call to restore."""
    model, direction = getattr(live, 'self_model', None), getattr(live, 'direction_clear', None)
    if model is None or direction is None:
        return

    def direction_clear(linear, known_free=None, post_gap_free=None):
        observed = live.observed
        live.observed = lambda x, y, margin=.04: observed(x, y, margin=margin) or model.shadowed(x, y)
        try:
            return direction(linear, known_free=known_free, post_gap_free=post_gap_free)
        finally:
            del live.observed  # back to the class method: the swept-body check stays strict
    live.direction_clear = direction_clear


def controller_class(legacy, trigger, *, search_only=False, stress_type=None, require_high=True, fake_approach=False):
    class Controller(legacy.GazeApproach):
        def __init__(self, config, settings, packets):
            self.attention = Attention()
            self.look = LookAround()
            self.resume_search = False
            self.searching = False
            self.packets = packets
            self.turned_at = -math.inf  # clock() of the last non-zero turn output
            self.last_preview = 0.
            self.last_line = ''
            self.verdict = None
            self.person_seen = -math.inf
            self.recognized_at = -math.inf
            self.waiting_since = None
            self.mismatch_since = None
            self.locked_at = None
            self.lost_notified = False
            self.command_seen = None  # (monotonic, linear, angular) of the last /cmd_vel from any sender
            super().__init__(config, settings, enable_motion=True, obstacle_stop=not MOTOR_CHECK)
            self.ignored = {}  # HD: message -> monotonic time it was last printed
            self.guard_reset = None
            self.reset_at = -math.inf
            if stress_type is not None:
                self.create_subscription(stress_type, '/stress/result', self.on_stress, 10)

        @property
        def preferred_person(self):
            """Face ID to keep when several people are in view: the locked one, the one being counted,
            else the one whose stress was measured."""
            current = self.attention.current
            identity = (self.attention.locked or (current.identity if current is not None else None)
                        or (self.verdict[0] if self.verdict else None))
            return identity[1] if identity else None

        def stop_error(self, message):
            """HD: print a stop that is ignored (at most every STOP_LOG_SECONDS per message)."""
            now = time.monotonic()
            if now - self.ignored.get(message, -math.inf) >= STOP_LOG_SECONDS:
                self.ignored[message] = now
                print(f'[停止エラー(無視)] {message}', flush=True)

        def release_guard(self):
            """HD: the body guard latched and zeroes the wheels. Send zero so it counts as stationary, then reset it."""
            self.zero()
            now = time.monotonic()
            if self.guard_reset is None:
                self.guard_reset = self.create_client(trigger, '/front_stop/reset')
            if now - self.reset_at < .5 or not self.guard_reset.service_is_ready():
                return
            self.reset_at = now

            def done(future):
                try:
                    result = future.result()
                    self.stop_error(f'停止処理の異常停止を自動解除: {"成功" if result.success else "失敗"} ({result.message})')
                except Exception as error:
                    self.stop_error(f'停止処理の異常停止を自動解除できません: {error}')
            self.guard_reset.call_async(trigger.Request()).add_done_callback(done)


        def on_guard(self, message):
            """Say once when the independent guard latches its stop: what stopped it, and how to release it."""
            first = self.guard is None
            before = self.guard or {}
            super().on_guard(message)
            guard = self.guard or {}
            if guard.get('latched') and not before.get('latched'):
                print(self.latch_report(None if first else before, guard), flush=True)

        def latch_report(self, before, guard):
            """The guard publishes only 'latched_stop'; rebuild its cause (StopGate.decide order) from what is seen here."""
            hint = '周囲を確認し、リポジトリ直下で make release を実行してください'
            if before is None:
                return f'停止処理の異常停止: この試行の開始前から保持されています(原因はその時の試行の表示を参照)。{hint}'
            age = guard.get('scan_age_s', math.nan)
            try:
                senders, safe = self.count_publishers('/cmd_vel'), self.count_publishers('/cmd_vel_safe')
            except Exception:  # node already shutting down
                senders = safe = None
            seen = self.command_seen
            gap = time.monotonic() - seen[0] if seen else math.inf
            if not age < .5:
                cause = f'LiDARスキャンが{age:.2f}秒届いていません(scan_stale)'
            elif senders is not None and (senders > 1 or safe != 1):
                cause = f'走行指令の送信元が不正です(/cmd_vel {senders}個・/cmd_vel_safe {safe}個, command_endpoints)'
            elif not guard.get('filtered_scan_healthy', True):
                cause = f'LiDARスキャンが不正と判定されました({guard.get("scan_reason")}, invalid_scan)'
            elif gap >= .3:
                cause = f'走行中の指令が{gap:.2f}秒途切れました(command_stale)'
            else:
                cause = '特定できません'
            last = f'速度{seen[1]:.2f}m/s・旋回{seen[2]:.2f}rad/s・{gap:.2f}秒前' if seen else 'なし'
            return (f'停止処理の異常停止(走行中): {cause}\n'
                    f'  直前の停止処理: 判定={before.get("reason")} スキャン={before.get("scan_reason")} '
                    f'走行={before.get("motion_reason")} スキャン経過={before.get("scan_age_s", math.nan):.2f}秒\n'
                    f'  最後の走行指令: {last}\n'
                    f'  試行の状態: {getattr(self, "state", None)} {getattr(self, "message", "")}\n'
                    f'  {hint}')

        def on_stress(self, message):
            try:
                value = json.loads(message.data)
                self.verdict = ((value['session'], value['person']), float(value['stamp']), value['high'] is True)
            except (ValueError, TypeError, KeyError):
                self.verdict = None

        def stress_passed(self, now):
            if stress_type is None or HD_NO_STOP:  # HD: approach whatever the stress (user, 2026-12-09)
                return True
            if self.verdict is None:
                return False
            identity, stamp, high = self.verdict
            # Approach only the face whose stress was measured; require_high=False ignores the value itself.
            return ((high or not require_high) and self.attention.current is not None
                    and identity == self.attention.current.identity
                    and -.1 <= now - stamp <= VERDICT_AGE)

        def on_target(self, _message):
            # The local camera reader is the sole source for this trial.
            return

        def preview(self, _request, response):
            return self.reject(response)

        def start(self, _request, response):
            return self.reject(response)

        def heartbeat(self, _request, response):
            return self.reject(response)

        @staticmethod
        def reject(response):
            response.success = False
            response.message = f'この試験では{HOLD_SECONDS:g}秒の確認と内部の安全確認から開始します'
            return response

        def sensors_ready(self):
            try:
                super().sensors_ready()
                if not MOTOR_CHECK and self.guard.get('obstacle_stop_enabled') is not True:
                    raise ValueError('本体の障害物停止をONにしてください')
            except Exception as error:
                if not HD_NO_STOP:
                    raise
                self.stop_error(str(error))

        def person(self):
            try:
                return self.checked_person()
            except ValueError as error:
                if not HD_NO_STOP or getattr(self, 'one_look', None) is None:
                    raise
                self.stop_error(str(error))
                return 0., self.one_look.image_error(self.config)

        def checked_person(self):
            current = self.attention.current
            if self.attention.ended or current is None or current.identity != self.attention.locked:
                raise ValueError('同じ対象の新しい顔向きを確認できません')
            track = self.one_look
            track.context(self.target.source, self.target.person_id)
            if NEAR_STOP_ONLY:  # no camera/LiDAR agreement checks
                return 0., track.image_error(self.config)
            relative = math.atan2(track.y - self.config.camera_y_m, track.x - self.config.camera_x_m)
            relative -= math.radians(self.config.camera_yaw_deg)
            if abs(relative) >= math.radians(45):
                raise ValueError('LiDARの追跡位置がカメラの範囲外です')
            # Rough angle check: put the camera face at the LiDAR range r and compare directions.
            # Camera latency and turning shift it: judge only images captured after the robot settled,
            # and stop only on a mismatch that persists.
            seen = self.camera_bearing(current, math.hypot(track.x, track.y))
            diff = None if seen is None else seen - math.atan2(track.y, track.x)
            gap = None if diff is None else abs(math.atan2(math.sin(diff), math.cos(diff)))
            if current.stamp <= self.turned_at + TURN_SETTLE_SECONDS or gap is None:
                pass
            elif gap > math.radians(MISMATCH_DEG):
                self.mismatch_since = self.mismatch_since or time.monotonic()
                if time.monotonic() - self.mismatch_since > MISMATCH_SECONDS:
                    raise ValueError('人物とLiDARの追跡位置が一致しません')
            else:
                self.mismatch_since = None
            return 0., track.image_error(self.config)

        def camera_bearing(self, observation, distance):
            """Direction (base_link, rad) of the camera's person at the given range; same geometry as preview()."""
            try:
                x, _, width, _ = observation.scaled_box(self.config.image_width, self.config.image_height)
            except ValueError:
                return None
            ray = math.atan2(self.config.cx_px - (x + width / 2), self.config.fx_px) + math.radians(self.config.camera_yaw_deg)
            cx, cy = self.config.camera_x_m, self.config.camera_y_m
            dot = cx * math.cos(ray) + cy * math.sin(ray)
            disc = dot * dot + distance * distance - cx * cx - cy * cy
            if disc < 0:
                return None
            length = -dot + math.sqrt(disc)
            return math.atan2(cy + length * math.sin(ray), cx + length * math.cos(ray))

        def finish(self, state, message):
            if HD_NO_STOP and state in ('error', 'timeout') and self.armed:
                self.stop_error(message)
                if self.motion_active and self.publisher is not None:  # keep the last command fresh for the guard
                    command = legacy.base.Twist()
                    command.linear.x, command.angular.z = getattr(self, 'output', (0., 0.))
                    self.publisher.publish(command)
                return
            if state == 'arrived':
                chime(2)
            if getattr(self, 'lidar_range', None) is not None:
                print(f'LiDAR距離 {self.lidar_range:.2f}m / 停止距離 {self.settings.stop_distance_m:.2f}m (中心間)', flush=True)
            points = getattr(getattr(self, 'live', None), 'points', None)
            if points and 'near_obstacle' in message:
                x, y = min(points, key=lambda point: math.hypot(*point))
                print(f'最も近いLiDAR点: x={x:.2f}m(前) y={y:.2f}m(左) 距離{math.hypot(x, y):.2f}m', flush=True)
            note = self.unobserved_note()
            if note and ('unobserved' in message or '進行方向' in message):
                print(note, flush=True)
            self.attention.stop(message)
            super().finish(state, message)

        def unobserved_note(self):
            """Which travel-side sample the scan could not see, for the 'unobserved' stops."""
            live = getattr(self, 'live', None)
            point = getattr(live, 'unobserved', None)
            if point is None:
                return ''
            x, y = point
            model = getattr(live, 'self_model', None)
            shadow = model is not None and model.shadowed(x, y)
            return (f'見えなかった点: x={x:.2f}m(前) y={y:.2f}m(左) 柱の影={"はい" if shadow else "いいえ"} '
                    f'地図の補助={getattr(self, "map_note", "未確認")}')

        def keep_tracking(self):
            """Camera lost while armed: keep the LiDAR track current at zero output, so the
            TARGET_GRACE_SECONDS wait is not cut short by the tracker's MAX_GAP_S."""
            track = getattr(self, 'one_look', None)
            if track is None or track.failed:
                return
            now = self.clock()
            for scan, received in reversed(self.scans):
                stamp = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
                if time.monotonic() - received > .5 or not -.1 <= now - stamp <= .5:
                    continue
                if track.last_stamp is not None and stamp <= track.last_stamp:
                    return
                try:
                    live, _ = self.verified_scan(scan)
                except (legacy.base.TransformException, legacy.base.RawScanPending):
                    continue
                try:
                    track.update(live.points, stamp, now, 0., 0.)  # a lost reflection raises: tick() ends the attempt
                except legacy.ReflectionPending:
                    pass
                return

        def subscribe_map(self):
            """Keep the latest /map_dynamic, as the independent guard does (real runs only).
            No /cmd_vel subscription here: the base sends motion only while its publisher has exactly one
            subscriber (the guard), so a second one in this node made every output zero (found 2026-12-09, HD)."""
            from nav_msgs.msg import OccupancyGrid
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            import numpy
            self.free_map = None

            def on_map(message):
                if len(message.data) == message.info.width * message.info.height:
                    values = numpy.asarray(message.data).reshape(message.info.height, message.info.width)
                    self.free_map = (message.info, values, time.monotonic())
            self.create_subscription(OccupancyGrid, '/map_dynamic', on_map, QoSProfile(
                depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))

        def verified_scan(self, scan):
            live, laser = super().verified_scan(scan)
            if NEAR_STOP_ONLY:
                near_stop_only(live)
            else:
                post_shadow_counts_as_seen(live)
            current = getattr(self, 'free_map', None)
            if current is None or time.monotonic() - current[2] > 5:
                self.map_note = 'なし(地図が5秒以上古い)'
                return live, laser
            # Same map evidence as the output guard: a frame-post shadow in the travel corridor is accepted only
            # where the fresh map shows the whole area free. Without it allows() is as strict as before.
            from live_scan_safety import guard_map_free, swept_protection_known_free
            from scan_projection import planar_pose
            try:
                pose = planar_pose(self.buffer.lookup_transform(
                    'map', 'base_link', legacy.base.rclpy.time.Time.from_msg(scan.header.stamp)).transform)
            except legacy.base.TransformException:
                self.map_note = 'なし(地図上の位置が取れない)'
                return live, laser
            self.map_note = 'あり'
            info, values, _ = current
            allows = live.allows
            live.allows = lambda linear, angular, known_free=None, post_gap_free=None: allows(
                linear, angular, known_free=lambda x, y: guard_map_free(info, values, pose, x, y),
                post_gap_free=lambda: swept_protection_known_free(info, values, pose, linear))
            return live, laser

        def search_space(self, angular):
            now = self.clock()
            for scan, received in reversed(self.scans):
                stamp = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
                if time.monotonic() - received > .5 or not -.1 <= now - stamp <= .5:
                    continue
                try:
                    live, _ = self.verified_scan(scan)
                except (legacy.base.TransformException, legacy.base.RawScanPending):
                    continue
                allowed, reason = live.allows(0., angular)
                if not allowed and HD_NO_STOP:
                    self.stop_error('旋回に必要な空間を確認できません: ' + reason)
                elif not allowed:
                    raise ValueError('旋回に必要な空間を確認できません: ' + reason)
                self.live = live
                return
            raise ValueError('探索用の新しいLiDARスキャンを待っています')

        def stop_search(self):
            self.look.interrupt()
            if self.searching:
                self.zero()
                self.release_at = time.monotonic() + .5

        def control_search(self):
            if self.searching and self.release_at is not None:
                super().control()
                self.searching = self.publisher is not None
                return True
            # During evaluation a short detection dropout must not turn the robot away.
            holding = stress_type is not None and self.clock() - self.person_seen < PERSON_HOLD
            if (self.attention.ended or self.attention.locked or self.armed or holding
                    or not self.look.ready(self.clock())):
                if not self.searching:
                    return False
                self.stop_search()
                self.state = 'idle'
                self.message = '探索の旋回を止め、カメラの判定を待っています'
                return True
            if self.publisher is not None and not self.searching:
                return False
            started = time.monotonic()
            try:
                self.sensors_ready()
                if not self.searching:
                    self.search_space(self.look.PULSES[self.look.index][0])
                    self.publisher = self.create_publisher(legacy.base.Twist, '/cmd_vel', 10)
                    self.searching = True
                    self.search_output_after = time.monotonic() + .3
                    self.state = 'search_waiting'
                    self.message = '停止して探索の準備をしています'
                if time.monotonic() < self.search_output_after:
                    self.zero()
                    return True
                if self.publisher.get_subscription_count() != 1:
                    if not HD_NO_STOP:
                        raise ValueError('探索の速度指令の接続先を確認できません')
                    self.stop_error('探索の速度指令の接続先を確認できません')
                angular = self.look.command(time.monotonic())
                if not angular:
                    if self.look.finished:
                        self.stop_search()
                        self.state = 'idle'
                        self.message = '探索を終え、停止して人物を待っています'
                    else:
                        self.zero()
                        self.state = 'search_waiting'
                        self.message = '停止して人を探しています'
                    return True
                self.search_space(angular)
                if time.monotonic() - started > .2 or not self.look.ready(self.clock()):
                    if not HD_NO_STOP:
                        raise ValueError('カメラまたはLiDARの確認が遅れました')
                    self.stop_error('カメラまたはLiDARの確認が遅れました')
                command = legacy.base.Twist()
                command.angular.z = angular
                self.publisher.publish(command)
                self.output = (0., angular)
                self.state = 'search_turning'
                self.message = '右に向いて人を探しています' if angular < 0 else '左に向いて人を探しています'
            except ValueError as error:
                self.stop_search()
                self.state = 'idle'
                self.message = str(error)
            return True

        def control(self):
            now = self.clock()
            if self.resume_search and self.publisher is None:
                self.attention = Attention()
                self.look = LookAround()
                self.resume_search = False
            if HD_NO_STOP and (self.guard or {}).get('latched'):
                self.release_guard()
                return
            if self.armed and self.attention.ended:
                # Locked and armed (measuring or moving): a camera dropout only pauses; the grace below decides.
                previous_attention = self.attention
                self.attention = Attention()
                self.attention.locked = previous_attention.locked
                self.attention.high_water = previous_attention.high_water
            while not self.attention.ended:
                try:
                    seen, reason = self.packets.get_nowait()
                except Empty:
                    break
                self.look.feed(seen)
                if isinstance(seen, Observation) or reason == '顔がこちらを向くのを待っています':
                    if now - self.recognized_at > PERSON_HOLD:  # a confirmed person is in view
                        chime()
                    self.recognized_at = now
                    self.lost_notified = False
                if isinstance(seen, Observation):
                    self.person_seen = seen.stamp
                if search_only and isinstance(seen, Observation) and -.1 <= now - seen.stamp <= MAX_AGE:
                    self.finish('search_complete', '人物を確認したため探索を終了しました')
                    break
                if (self.armed and self.attention.current is None
                        and isinstance(seen, Observation) and seen.identity == self.attention.locked
                        and -.1 <= now - seen.stamp <= MAX_AGE
                        and seen.stamp > self.attention.high_water.stamp):
                    self.attention.current = seen
                if HD_NO_STOP and self.armed:  # locked: camera faults are printed, never end the attempt
                    if isinstance(seen, Observation) and seen.identity == self.attention.locked:
                        self.attention.current = self.attention.high_water = seen
                    else:
                        self.stop_error('カメラ判定(無視): ' + reason)
                    continue
                self.attention.feed(None if self.searching else seen, reason, now)
            if (self.recognized_at > -math.inf and not self.lost_notified
                    and now - self.recognized_at > PERSON_HOLD):
                self.lost_notified = True  # once per loss; re-armed when the person is recognized again
                chime(low=True)
            if self.attention.ended:  # nobody reads the camera while waiting to restart: drop it so the queue cannot overflow
                while not self.packets.empty():
                    try:
                        self.packets.get_nowait()
                    except Empty:
                        break
            if HD_NO_STOP and self.armed:
                if not self.motion_active and getattr(self, 'one_look', None) is not None:
                    self.one_look.created = self.clock()  # 'Initial look expired' must not block the start
            else:
                self.attention.expire(now)
            track = getattr(self, "one_look", None)
            if track is not None and not track.failed:
                # The camera keeps estimating where the locked person is; LiDAR looks there first.
                current = self.attention.current
                track.hint = None
                if (current is not None and current.identity == self.attention.locked
                        and -.1 <= now - current.stamp <= MAX_AGE):
                    track.hint = self.camera_bearing(current, math.hypot(track.x, track.y))
            if self.motion_active and getattr(self, 'output', (0., 0.))[0] == 0.:
                # Stopped or turning in place (obstacle wait, re-check, facing the person) is not "no progress".
                self.progress_at = time.monotonic()
            lost = self.armed and (self.attention.ended or self.attention.current is None)
            if lost and HD_NO_STOP:  # drive on to the dead-reckoned target without the camera
                self.stop_error('対象のカメラ判定が途切れました: ' + self.attention.reason)
            elif lost:
                self.zero()
                since = self.started if self.motion_active else self.locked_at
                if time.monotonic() - since >= TARGET_GRACE_SECONDS:
                    self.finish('timeout', '対象を追跡できなくなったため停止し、人物探索に戻ります')
                    self.resume_search = True
                else:
                    self.keep_tracking()
                    return
            if self.attention.ended and self.armed:
                self.finish('error', self.attention.reason)
            handled_search = self.control_search()
            if not handled_search:
                if not self.attention.ended:
                    if not search_only:
                        self.advance(now)
                    elif self.look.finished:
                        self.finish('search_complete', '探索旋回を終了しました')
                if self.motion_active:
                    self.observer_heartbeat_at = time.monotonic()
                super().control()
            if abs(getattr(self, 'output', (0., 0.))[1]) > 1e-6:
                self.turned_at = now
            if self.motion_active and self.state in ('waiting_obstacle', 'waiting_distance'):
                # The robot is stopped while waiting; a brief unobserved/obstacle frame may clear. Give up after a while.
                if self.waiting_since is None:
                    self.waiting_since = now
                    note = self.unobserved_note()
                    if note and ('unobserved' in self.message or '進行方向' in self.message):
                        print(note, flush=True)
                if now - self.waiting_since > WAIT_SECONDS:
                    self.finish('error', '接近を中断しました: ' + self.message)
            else:
                self.waiting_since = None
            if self.publisher is not None:  # for latch_report: this node is the only /cmd_vel sender
                self.command_seen = (time.monotonic(), *self.output)
            if HD_NO_STOP and self.armed and time.monotonic() - getattr(self, 'status_at', -math.inf) >= 1.:
                self.status_at = time.monotonic()  # HD: what the attempt is doing, once a second
                count = self.count_subscribers('/cmd_vel')
                print(f'[HD状態] 状態={self.state} 走行中={self.motion_active} 出力={self.output[0]:.2f}m/s '
                      f'{self.output[1]:.2f}rad/s 距離={self.lidar_range or 0:.2f}m 指令の受信先={count} {self.message}',
                      flush=True)
            if self.attention.ended:
                line = '停止: ' + self.attention.reason
            elif self.attention.locked:
                line = self.message
            elif self.attention.current and self.attention.seconds < HOLD_SECONDS:
                line = f'顔向きの合計 {self.attention.seconds:.1f} / {HOLD_SECONDS:.1f}秒'
            elif handled_search:
                line = self.message
            else:
                line = self.attention.reason
            if line != self.last_line:
                print(line, flush=True)
                self.last_line = line

        def advance(self, now):
            if self.attention.locked:
                if self.state == 'preview' and not self.motion_active:
                    if self.publisher is not None:
                        # A /cmd_vel output left from the previous attempt (zero already sent by finish()): the base
                        # releases it only on an unarmed tick, and preview() re-armed first, so start() would refuse.
                        self.destroy_publisher(self.publisher)
                        self.publisher = self.release_at = None
                    result = super().start(trigger.Request(), trigger.Response())
                    if HD_NO_STOP and result.success:  # an extra listener (ros2 topic echo) must not zero the output
                        count = self.publisher.get_subscription_count
                        self.publisher.get_subscription_count = lambda: min(count(), 1)
                    if not result.success:
                        detail = (f' (内部状態: 計測中={self.armed} 状態={self.state} '
                                  f'速度指令の出力={"残っている" if self.publisher is not None else "なし"})')
                        self.finish('error', result.message + detail)
                return
            measured = self.stress_passed(now)
            # A stress verdict for this face (its window already took ~2 s of this face) shortens the gaze check.
            hold = STRESS_HOLD_SECONDS if stress_type is not None and measured else HOLD_SECONDS
            if not self.attention.ready(now, hold) or now - self.last_preview < .25:
                return
            if not measured:
                self.attention.reason = (f'{HOLD_SECONDS:g}秒確認済み・ストレス評価がしきい値以上になるのを待っています'
                                         if require_high else f'{HOLD_SECONDS:g}秒確認済み・この人のストレス評価を待っています')
                return
            if fake_approach:  # skip LiDAR ranging and driving; everything around it runs as usual
                if self.attention.lock(self.clock(), hold):
                    self.finish('arrived', '接近は成功したものとして扱いました(走行なし)')
                return
            self.last_preview = now
            current = self.attention.current
            x, y, width, height = current.scaled_box(self.config.image_width, self.config.image_height)
            self.target = SimpleNamespace(source='attention:' + current.session, person_id=current.person,
                                          stamp=current.stamp, bbox=(x, y, width, height),
                                          body_box=[x, y, x + width, y + height])
            self.body_box = self.target.body_box
            result = super().preview(trigger.Request(), trigger.Response())
            if not result.success:
                self.attention.reason = f'{HOLD_SECONDS:g}秒確認済み・距離確認待ち: ' + result.message
                return
            if HD_NO_STOP:  # armed by preview: an unlocked gate would never start (preview refuses while armed)
                self.attention.locked = current.identity
            if not self.attention.locked and not self.attention.lock(self.clock(), hold):
                self.finish('error', '開始直前に顔向きの判定が古くなりました')
            else:
                self.locked_at = time.monotonic()
                self.message = f'{HOLD_SECONDS:g}秒確認済み・LiDARで同じ方向の反射を確認中'

    return Controller


def drive(args, camera, angles):
    import fcntl
    from run import CODE, approach_settings, read_status, stress_node

    import importlib.util

    root = args.root  # runtime: ROS install, logs, running services
    # Approach code comes from this repository's copy, not from the runtime folder.
    sys.path[:0] = [str(CODE/'updates/gaze-approach-test-20261113'), str(CODE/'tools')]
    for name in SHARED_MODULES:
        spec = importlib.util.spec_from_file_location(name, root/'tools'/f'{name}.py')
        module = sys.modules[name] = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    import gaze_surface_track
    gaze_surface_track.DEAD_RECKON = MOTOR_CHECK  # wheels lifted: drive to the first fix by dead reckoning
    from live_view_recovery import require_idle
    from reload_motion import wait_zero_output
    import controller as legacy
    from std_srvs.srv import Trigger

    if not (root/'logs').is_dir():
        raise RuntimeError('既存ROS2の作業フォルダーを確認してください')
    with (root/'logs/body-approach-test.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        wait_zero_output()
        require_idle(root)
        if not MOTOR_CHECK and not legacy.base.OBSTACLE_STOP_ENABLED:
            raise RuntimeError('本体の障害物停止がOFFです。この試験にはONが必要です')
        shape = legacy.SHAPE_SETTINGS
        center_distance = shape.robot_radius_m + max(args.stop_clearance, shape.human_clearance_m)
        settings = legacy.ShapeApproachSettings(linear_mps=.1, angular_rps=.4, max_duration_s=None,
            stop_distance_m=center_distance, reference_distance_m=max(1.5, center_distance+.1))
        config = legacy.base.Configuration.load(CODE/'tools/camera_approach/config.json')
        if args.search_only:
            print('実機試験: 人物探索の旋回', flush=True)
        elif getattr(args, 'fake_approach', False):
            print('実機試験: 接近走行は行わず、条件成立で到着したものとして扱います', flush=True)
        else:
            print(f'走行を許可した試験・外縁からの停止判定 {center_distance - shape.robot_radius_m:.2f}m', flush=True)
        stress_type = None
        require_high = approach_settings()['require_high_stress']
        if args.stress_url and not args.search_only and not getattr(args, 'skip_stress', False):
            from std_msgs.msg import String as stress_type
            if not require_high:  # still only the face whose stress was measured
                print('ストレスを測った人に、値に関係なく接近します(approach_settings.json の require_high_stress: false)',
                      flush=True)
        with camera(args) as child, stress_node(args):
            outcome = run_node(legacy, Trigger, args.camera_port, angles, child, config, settings, read_status,
                     search_only=args.search_only, stress_type=stress_type, require_high=require_high,
                     fake_approach=getattr(args, 'fake_approach', False),
                     repeat=not (args.search_only or args.require_arrival))
        if args.require_arrival:
            if outcome not in ('arrived', 'at_standoff'):
                raise RuntimeError('対象への到着を確認できませんでした')
            wait_zero_output()


def trial_over(node):
    """Attempt finished and stopped. While armed an ended gate is only a camera dropout, never the end
    (field log 2026-12-09, HD: 'カメラの判定が古くなりました' before the start ended the whole run)."""
    return node.attention.ended and node.publisher is None and not node.resume_search and not node.armed


def run_node(legacy, trigger, port, angles, child, config, settings, read_status, *, search_only=False,
             stress_type=None, require_high=True, repeat=False, fake_approach=False):
    packets = Queue(maxsize=32)
    stop = threading.Event()

    def poll_camera():
        while not stop.is_set():
            if child is not None and child.poll() is not None:
                row = None, '人物認識カメラが終了しました'
            else:
                row = read_status(port, *angles, node.preferred_person)
            try:
                packets.put_nowait(row)
            except Full:
                # The control loop stalled: each row is a full snapshot, so drop the oldest and keep the newest.
                # Attention's stamp checks still end a trial whose images really went stale.
                try:
                    packets.get_nowait()
                except Empty:
                    pass
                packets.put_nowait(row)
            stop.wait(.04)

    base = legacy.base
    remaps = ['--ros-args', '-r', '__node:=attention_approach',
              '-r', '/person_target:=/attention_approach/unused_target',
              '-r', '/camera_approach/status:=/attention_approach/status']
    for action in ('preview', 'start', 'stop', 'heartbeat'):
        remaps.extend(['-r', f'/camera_approach/{action}:=/attention_approach/{action}'])
    from rclpy.signals import SignalHandlerOptions
    # Ctrl+C raises KeyboardInterrupt with ROS still up, so finally can send zero; otherwise the guard keeps
    # the last nonzero command, sees it go stale and latches its stop.
    base.rclpy.init(args=remaps, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    worker = threading.Thread(target=poll_camera, daemon=True)
    try:
        controller = controller_class(legacy, trigger, search_only=search_only, stress_type=stress_type,
                                      require_high=require_high, fake_approach=fake_approach)
        node = controller(config, settings, packets)
        node.subscribe_map()
        worker.start()
        rearm = None
        while base.rclpy.ok():
            base.rclpy.spin_once(node, timeout_sec=.05)
            if trial_over(node):
                if not repeat:
                    print('試行を終了しました。再実行するまで待機します。', flush=True)
                    return node.state
                if rearm is None:
                    rearm = time.monotonic() + RESTART_SECONDS
                    print(f'試行を終了しました。{RESTART_SECONDS:g}秒後に人物探索へ戻ります。', flush=True)
                elif time.monotonic() >= rearm:
                    node.resume_search = True  # control() starts a fresh search and attention gate
                    rearm = None
    except (KeyboardInterrupt, base.ExternalShutdownException):
        pass
    finally:
        stop.set()
        if worker.is_alive():
            worker.join(timeout=1)
        if node is not None:
            if base.rclpy.ok():
                node.zero()
                time.sleep(.2)  # let the zero reach the guard before the publisher goes away
            node.destroy_node()
        if base.rclpy.ok():
            base.rclpy.shutdown()
