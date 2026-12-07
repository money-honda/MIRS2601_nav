"""Single-attempt person approach using the existing guarded ROS controller."""
import argparse
from pathlib import Path
from queue import Empty
from types import SimpleNamespace
import time

from attention import Attention, MAX_AGE, MAX_GAP, Observation, STALE_IMAGE, WAITING_FACE_DIRECTION, WAITING_IMAGE
from ros_trial import controller_class as original_controller, drive
from run import DEFAULT_ROOT, camera, settings


SESSION_LIMIT_SECONDS = 45
MOTION_LIMIT_SECONDS = 20
RANGE_RETRY_SECONDS = .25


class ApproachAttention(Attention):
    def reset(self, reason):
        if self.locked is None:
            self.totals.clear()
        super().reset(reason)

    def feed(self, seen, reason, now):
        if not self.ended and self.locked is None:
            if not isinstance(seen, Observation):
                if reason in (WAITING_IMAGE, STALE_IMAGE):
                    super().feed(seen, reason, now)
                    return
                if reason == WAITING_FACE_DIRECTION:
                    self.current = None
                    self.reason = reason
                else:
                    self.reset(reason)
                return
            previous = self.current
            if self.high_water and self.high_water.identity != seen.identity:
                self.reset(reason)
            elif previous and seen.stamp - previous.stamp > MAX_GAP:
                self.reset(reason)
        super().feed(seen, reason, now)


def controller_class(legacy, trigger, *, search_only=False):
    if search_only:
        raise ValueError('この接近プログラムには探索のみのモードがありません')
    guarded_search = original_controller(legacy, trigger)

    class Controller(guarded_search):
        def __init__(self, config, motion_settings, packets, overflow):
            super().__init__(config, motion_settings, packets, overflow)
            self.attention = ApproachAttention()
            self.deadline = time.monotonic() + SESSION_LIMIT_SECONDS
            self.stage = '人物確認'

        def person(self):
            self.attention.expire(self.clock())
            return super().person()

        def finish(self, state, message):
            super().finish(state, message)
            self.report('停止: ' + message)

        def report(self, line):
            if line != self.last_line:
                print(line, flush=True)
                self.last_line = line

        def control(self):
            self.step()
            if not self.attention.ended:
                self.report(f'{self.stage}: {self.message}')

        def step(self):
            if self.attention.ended:
                legacy.GazeApproach.control(self)
                return
            if self.overflow.is_set():
                self.finish('error', 'カメラ判定を処理しきれませんでした')
                return
            if time.monotonic() >= self.deadline:
                self.finish('timeout', '試行の時間上限に達しました')
                return

            now = self.clock()
            while not self.attention.ended:
                try:
                    seen, reason = self.packets.get_nowait()
                except Empty:
                    break
                self.look.feed(seen)
                if not self.searching:
                    self.attention.feed(seen, reason, now)
            self.attention.expire(self.clock())
            if self.attention.ended:
                self.finish('error', self.attention.reason)
                return
            if self.control_search():
                self.stage = '探索'
                return

            if not self.armed:
                self.acquire_range()
                return
            if self.state == 'preview' and not self.motion_active:
                result = legacy.GazeApproach.start(self, trigger.Request(), trigger.Response())
                if self.attention.ended:
                    return
                if not result.success:
                    self.finish('error', '接近を開始できません: ' + result.message)
                    return
                self.stage = '接近'

            legacy.GazeApproach.control(self)
            if self.motion_active and self.state in ('waiting_obstacle', 'waiting_distance'):
                self.finish('error', '接近を中断しました: ' + self.message)

        def acquire_range(self):
            now = self.clock()
            self.stage = '人物確認'
            self.message = self.attention.reason
            if not self.attention.ready(now):
                if self.attention.current is not None:
                    self.message += f' ({self.attention.seconds:.1f}秒)'
                return
            self.stage = 'LiDAR確認'
            self.message = 'カメラで確認した人の距離を計測しています'
            if now - self.last_preview < RANGE_RETRY_SECONDS:
                return
            self.last_preview = now
            current = self.attention.current
            x, y, width, height = current.scaled_box(self.config.image_width, self.config.image_height)
            self.body_box = [x, y, x + width, y + height]
            self.target = SimpleNamespace(source='approach-v2:' + current.session, person_id=current.person,
                                          stamp=current.stamp, body_box=self.body_box)
            result = legacy.GazeApproach.preview(self, trigger.Request(), trigger.Response())
            self.message = result.message
            if result.success and not self.attention.lock(self.clock()):
                self.finish('error', '距離確認中に人物情報が古くなりました')

    return Controller


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--drive', action='store_true', required=True, help='実機で接近を試す')
    parser.add_argument('--root', type=Path, default=DEFAULT_ROOT)
    parser.add_argument('--camera-port', type=int, default=8786)
    args = parser.parse_args()
    if not 1024 <= args.camera_port <= 65535:
        parser.error('カメラ用ポートは1024～65535を指定してください')
    args.root = args.root.resolve()
    args.search_only = False
    args.require_arrival = True
    drive(args, camera, settings(args.root), make_controller=controller_class,
          max_motion_seconds=MOTION_LIMIT_SECONDS)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130)
    except (OSError, RuntimeError, ValueError, ImportError, KeyError) as error:
        raise SystemExit(f'接近試行を終了しました: {error}')
