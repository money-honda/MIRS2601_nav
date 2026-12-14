"""HD bench trial: the attention gate picks the person, LiDAR measures where they stand once, then the robot
drives to that point by dead reckoning (the commanded motion moves the goal), without the camera.

HD branch (user, 2026-12-09): every safety stop was deleted (obstacle, unobserved space, camera/LiDAR agreement,
stale camera or LiDAR, reflection tracking, guard latch, endpoint and sensor checks, stress gate). They are to be
re-implemented. Wheels lifted only; with make hd-guard the guard is a plain relay too.
Re-implemented so far: while driving, the attempt ends as arrived (the integration server then opens the
survey) once a LiDAR point ahead is within the stop distance; a point elsewhere within the shorter side
distance stops it without arriving (no survey)."""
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

PERSON_HOLD = 5.  # same as camera_entry.LOST_SECONDS
SHORTFALL_OK_M = .60  # stopped by something elsewhere this close (or closer) to the goal counts as arrived
NO_APPROACH_M = .30  # never drive into the last 30 cm to the goal: arrived when this close
TURN_TOLERANCE = .05  # rad: turn in place until the goal is this close to straight ahead, then drive straight
# Settings the running guard services read too (each loads its .json beside its own file). They are taken
# from the runtime folder, so on-site tuning there applies to this trial as well; all other code comes from the repo.
SHARED_MODULES = ('motion_settings', 'robot_shape_settings', 'robot_geometry', 'self_filter_model', 'encoder_runtime')
RESTART_SECONDS = 10.  # pause after a finished attempt before the next search
# The body guard latches when a moving command is not renewed within 0.3 s. A control-loop stall (0.25 s seen
# on 2026-12-10, right after the drive started) must not do that, so the last command is sent again from
# another thread after REPEAT_AFTER; a stall longer than REPEAT_LIMIT is left to the guard to stop.
REPEAT_AFTER = .1
REPEAT_LIMIT = 1.
NEW_SENDER_WAIT = .3  # a new /cmd_vel sender only sends zero this long, so the guard sees it before any motion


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


def controller_class(legacy, trigger, *, search_only=False, stress_type=None, fake_approach=False,
                     front_half_angle=math.pi, side_stop_m=0.):
    """front_half_angle [rad]: the sector around straight ahead where the stop distance ends the attempt as
    arrived; side_stop_m: robot center distance that stops it (not arrived) elsewhere. Defaults: all ahead."""
    class Controller(legacy.GazeApproach):
        def __init__(self, config, settings, packets):
            self.attention = Attention()
            self.look = LookAround()
            self.resume_search = False
            self.searching = False
            self.packets = packets
            self.last_preview = 0.
            self.last_line = ''
            self.session_id = os.environ.get('MIRS_SESSION_ID', '-')
            self.gaze_logged_for = set()
            self.drive_command_logged = False
            self.verdict = None
            self.person_seen = -math.inf
            self.recognized_at = -math.inf
            self.lost_notified = False
            self.goal = None  # (x, y) base_link of the measured person, moved by every command since
            self.moved_at = None
            self.nearest_m = None  # (front, other) robot center to the closest LiDAR point, from the newest scan
            self.status_at = -math.inf
            self.drive_after = 0.  # no motion before this (monotonic): a new sender's wait
            self.output_lock = threading.Lock()  # the command repeater thread shares the publisher
            self.sent = None  # (publisher, command, monotonic) of the last real command
            super().__init__(config, settings, enable_motion=True, obstacle_stop=False)
            if stress_type is not None:  # the stress verdict only picks the face among several people
                self.create_subscription(stress_type, '/stress/result', self.on_stress, 10)

        @property
        def preferred_person(self):
            """Face ID to keep when several people are in view: the locked one, the one being counted,
            else the one whose stress was measured."""
            current = self.attention.current
            identity = (self.attention.locked or (current.identity if current is not None else None)
                        or (self.verdict[0] if self.verdict else None))
            return identity[1] if identity else None

        def on_stress(self, message):
            try:
                value = json.loads(message.data)
                self.verdict = ((value['session'], value['person']), float(value['stamp']), value['high'] is True)
            except (ValueError, TypeError, KeyError):
                self.verdict = None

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
            response.message = f'この試験では{HOLD_SECONDS:g}秒の顔確認から開始します'
            return response

        def send(self, command):
            with self.output_lock:
                self.publisher.publish(command)
                self.sent = (self.publisher, command, time.monotonic())

        def log_timing(self, message):
            print(f'[接近計測] 時刻={time.time():.3f} セッション={self.session_id} {message}', flush=True)

        def zero(self):
            self.output = (0., 0.)
            if self.publisher is not None:
                self.send(legacy.base.Twist())

        def destroy_publisher(self, publisher):
            with self.output_lock:
                self.sent = None
                return super().destroy_publisher(publisher)

        def repeat_output(self, now):
            """Called from the repeater thread: send the last command again while the control loop is late."""
            with self.output_lock:
                if self.sent is None:
                    return False
                publisher, command, at = self.sent
                if publisher is not self.publisher or not REPEAT_AFTER <= now - at <= REPEAT_LIMIT:
                    return False
                publisher.publish(command)
                return True

        def finish(self, state, message):
            if state == 'arrived':
                chime(2)
            self.attention.stop(message)
            super().finish(state, message)  # base: zero, disarm, release the output after .5 s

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
            if not self.searching:
                self.publisher = self.create_publisher(legacy.base.Twist, '/cmd_vel', 10)
                self.searching = True
                self.search_output_after = time.monotonic() + .3  # let the guard see the new sender first
                self.state = 'search_waiting'
                self.message = '停止して探索の準備をしています'
            if time.monotonic() < self.search_output_after:
                self.zero()
                return True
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
            command = legacy.base.Twist()
            command.angular.z = angular
            self.send(command)
            self.output = (0., angular)
            self.state = 'search_turning'
            self.message = '右に向いて人を探しています' if angular < 0 else '左に向いて人を探しています'
            return True

        def control(self):
            now = self.clock()
            if self.resume_search and self.publisher is None:
                self.attention = Attention()
                self.look = LookAround()
                self.gaze_logged_for.clear()
                self.drive_command_logged = False
                self.resume_search = False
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
                if not self.armed:  # once driving, the camera is not used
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
            if not self.armed:
                self.attention.expire(now)
            handled_search = self.control_search()
            if not handled_search:
                if not self.armed and not self.attention.ended:
                    if not search_only:
                        self.advance(now)
                    elif self.look.finished:
                        self.finish('search_complete', '探索旋回を終了しました')
                if self.armed:
                    self.drive_step()
                else:
                    super().control()  # unarmed: zero and release the output
            if self.armed and time.monotonic() - self.status_at >= 1.:
                self.status_at = time.monotonic()  # what the attempt is doing, once a second
                print(f'[HD状態] 状態={self.state} 出力={self.output[0]:.2f}m/s {self.output[1]:.2f}rad/s '
                      f'目標まで={self.lidar_range or 0:.2f}m '
                      f'最も近い点(中心から)={"なし" if self.nearest_m is None else "前方{:.2f}m・前方以外{:.2f}m".format(*self.nearest_m)} 指令の受信先={self.count_subscribers("/cmd_vel")}',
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
            if not self.attention.ready(now):
                return
            current = self.attention.current
            if current.identity not in self.gaze_logged_for:
                self.gaze_logged_for.add(current.identity)
                self.log_timing(f'顔向き条件成立 人物ID={current.person} 撮影時刻={current.stamp:.3f} '
                                f'顔向きの累積={self.attention.seconds:.2f}秒')
            if now - self.last_preview < .25:
                return
            self.last_preview = now
            if fake_approach:  # skip LiDAR ranging and driving; everything around it runs as usual
                self.attention.locked = current.identity
                self.finish('arrived', '接近は成功したものとして扱いました(走行なし)')
                return
            try:
                self.begin(current)
            except Exception as error:  # no LiDAR scan paired with this image yet: the next image tries again
                self.attention.reason = f'{HOLD_SECONDS:g}秒確認済み・距離確認待ち: {error}'

        def begin(self, current):
            """Measure the person once (the LiDAR scan taken with this image), then start driving to that point."""
            x, y, width, height = current.scaled_box(self.config.image_width, self.config.image_height)
            self.target = SimpleNamespace(source='attention:' + current.session, person_id=current.person,
                                          stamp=current.stamp, bbox=(x, y, width, height),
                                          body_box=[x, y, x + width, y + height])
            self.body_box = self.target.body_box
            distance = self.distance(self.settings.reference_distance_m)
            bearing = self.range_details['bearing_rad']
            self.goal = (distance * math.cos(bearing), distance * math.sin(bearing))
            # Reuse a sender still open (the guard already knows it); replacing it right before moving could show
            # the guard two senders. A new one sends zero for NEW_SENDER_WAIT first, as the search does.
            if self.publisher is None:
                self.publisher = self.create_publisher(legacy.base.Twist, '/cmd_vel', 10)
                self.drive_after = time.monotonic() + NEW_SENDER_WAIT
            else:
                self.drive_after = time.monotonic()
            self.release_at = None
            self.attention.locked = current.identity
            self.armed = self.motion_active = True
            self.started = self.moved_at = time.monotonic()
            self.nearest_m = None
            self.output = (0., 0.)
            self.state = 'approaching'
            self.message = f'目標地点へ走行します(距離{distance:.2f}m・方向{math.degrees(bearing):+.0f}度)'

        def nearest(self):
            """(front, other): robot center to the closest point of the newest LiDAR scan within / outside
            front_half_angle of straight ahead (inf if none; the robot's own posts are already filtered out of
            /scan); None when there is no scan from the last 0.5 s or it cannot be read."""
            if not self.scans:
                return None
            scan, received = self.scans[-1]
            if time.monotonic() - received > .5:
                return None
            try:
                live, _laser = self.verified_scan(scan)
            except Exception:  # no transform yet / incomplete scan: the next scan tries again
                return None
            front = other = math.inf
            for x, y in live.points:
                if abs(math.atan2(y, x)) <= front_half_angle:
                    front = min(front, math.hypot(x, y))
                else:
                    other = min(other, math.hypot(x, y))
            return front, other

        def drive_step(self):
            """Stop as arrived (the survey follows) when LiDAR sees something ahead within the stop distance;
            stop without arriving when something elsewhere is within the shorter side distance; otherwise move
            the goal by the last command (dead reckoning), turn in place to face it, then drive straight."""
            ranges = self.nearest()
            if ranges is not None:
                self.nearest_m = front, other = ranges
                if front <= self.settings.stop_distance_m:
                    self.finish('arrived', f'前方の停止距離に達しました(中心から前方の最も近い点まで{front:.2f}m)')
                    return
                if other <= side_stop_m:
                    short = math.hypot(*self.goal) - self.settings.stop_distance_m  # still to go to the goal
                    if short <= SHORTFALL_OK_M:
                        self.finish('arrived', f'停止しましたが目標地点まであと{max(short, 0):.2f}mで許容範囲のため到着扱いにしました(中心から{other:.2f}m)')
                        return
                    self.finish('blocked', f'前方以外で停止距離に達したため停止しました(中心から{other:.2f}m・アンケートなし)')
                    return
            now = time.monotonic()
            if now < self.drive_after:  # new sender: zero (no dead reckoning) until the guard has seen it
                self.moved_at = now
                self.zero()
                return
            dt, self.moved_at = min(now - self.moved_at, .5), now
            linear, angular = self.output
            a = -angular * dt
            x, y = self.goal[0] - linear * dt, self.goal[1]
            self.goal = (math.cos(a) * x - math.sin(a) * y, math.sin(a) * x + math.cos(a) * y)
            self.lidar_range = math.hypot(*self.goal)
            if self.lidar_range <= self.settings.stop_distance_m + NO_APPROACH_M:
                self.finish('arrived', '目標地点に到着しました')
                return
            heading = math.atan2(self.goal[1], self.goal[0])
            if abs(heading) > TURN_TOLERANCE:
                linear, angular = 0., math.copysign(self.settings.angular_rps, heading)
            else:
                linear, angular = self.settings.linear_mps, 0.
            command = legacy.base.Twist()
            command.linear.x, command.angular.z = linear, angular
            self.send(command)
            self.output = (linear, angular)
            if not self.drive_command_logged and (linear or angular):
                self.drive_command_logged = True
                self.log_timing(f'接近開始（最初の非ゼロ走行指令を送信） '
                                f'並進={linear:.2f}m/s 旋回={angular:.2f}rad/s')

    return Controller


def drive(args, camera, angles):
    import fcntl
    from run import CODE, read_status, stress_node

    import importlib.util

    root = args.root  # runtime: ROS install, logs, running services
    # Approach code comes from this repository's copy, not from the runtime folder.
    sys.path[:0] = [str(CODE/'updates/gaze-approach-test-20261113'), str(CODE/'tools')]
    for name in SHARED_MODULES:
        spec = importlib.util.spec_from_file_location(name, root/'tools'/f'{name}.py')
        module = sys.modules[name] = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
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
        shape = legacy.SHAPE_SETTINGS
        center_distance = shape.robot_radius_m + args.stop_clearance  # approach_settings.json decides (30 cm on 2026-12-10)
        settings = legacy.ShapeApproachSettings(linear_mps=.1, angular_rps=.4, max_duration_s=None,
            stop_distance_m=center_distance, reference_distance_m=max(1.5, center_distance+.1))
        config = legacy.base.Configuration.load(CODE/'tools/camera_approach/config.json')
        if args.search_only:
            print('実機試験: 人物探索の旋回', flush=True)
        elif getattr(args, 'fake_approach', False):
            print('実機試験: 接近走行は行わず、条件成立で到着したものとして扱います', flush=True)
        else:
            print(f'HD試験(LiDARの停止距離以外の安全機構なし)・外縁からの停止距離: 前方±{args.front_half_angle:g}度 '
                  f'{center_distance - shape.robot_radius_m:.2f}m(到着・アンケートへ) / 前方以外 '
                  f'{args.side_clearance:.2f}m(停止のみ)', flush=True)
        stress_type = None
        if args.stress_url and not args.search_only and not getattr(args, 'skip_stress', False):
            from std_msgs.msg import String as stress_type
        with camera(args) as child, stress_node(args):
            outcome = run_node(legacy, Trigger, args.camera_port, angles, child, config, settings, read_status,
                     search_only=args.search_only, stress_type=stress_type,
                     fake_approach=getattr(args, 'fake_approach', False),
                     repeat=not (args.search_only or args.require_arrival),
                     front_half_angle=math.radians(args.front_half_angle),
                     side_stop_m=shape.robot_radius_m + args.side_clearance)
        if args.require_arrival:
            if outcome not in ('arrived', 'at_standoff'):
                raise RuntimeError('対象への到着を確認できませんでした')
            wait_zero_output()


def trial_over(node):
    """Attempt finished and its output released."""
    return node.attention.ended and node.publisher is None and not node.resume_search and not node.armed


def release_guard(rclpy, trigger, wait=3.):
    """Release the body guard (/front_stop/reset) before this attempt sends anything. The original guard latches
    when a moving command or the scan stops short (Ctrl+C mid-drive, a load spike) and only this service clears
    it; until then every command becomes zero. Each attempt is a fresh run.py, so this runs on every restart."""
    node = rclpy.create_node('attention_guard_reset')
    try:
        client = node.create_client(trigger, '/front_stop/reset')
        if not client.wait_for_service(timeout_sec=wait):
            print('ガードの解除サービス(/front_stop/reset)が見つかりません。そのまま続けます。', flush=True)
            return False
        future = client.call_async(trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=wait)
        reply = future.result() if future.done() else None
        if reply is None:
            print('ガードの解除に応答がありません。そのまま続けます。', flush=True)
            return False
        print('ガードを解除しました。' if reply.success else f'ガードを解除できませんでした: {reply.message}', flush=True)
        return reply.success
    finally:
        node.destroy_node()


def run_node(legacy, trigger, port, angles, child, config, settings, read_status, *, search_only=False,
             stress_type=None, repeat=False, fake_approach=False, **zones):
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
    # Ctrl+C raises KeyboardInterrupt with ROS still up, so finally can send zero.
    base.rclpy.init(args=remaps, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    worker = threading.Thread(target=poll_camera, daemon=True)

    def keep_output():  # renews the last command while the control loop is late (see REPEAT_AFTER)
        while not stop.wait(.05):
            node.repeat_output(time.monotonic())

    repeater = threading.Thread(target=keep_output, daemon=True)
    try:
        release_guard(base.rclpy, trigger)  # before the controller exists, so no command of ours is pending
        controller = controller_class(legacy, trigger, search_only=search_only, stress_type=stress_type,
                                      fake_approach=fake_approach, **zones)
        node = controller(config, settings, packets)
        worker.start()
        repeater.start()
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
        for thread in (worker, repeater):
            if thread.is_alive():
                thread.join(timeout=1)
        if node is not None:
            if base.rclpy.ok():
                node.zero()
                time.sleep(.2)  # let the zero reach the guard before the publisher goes away
            node.destroy_node()
        if base.rclpy.ok():
            base.rclpy.shutdown()
