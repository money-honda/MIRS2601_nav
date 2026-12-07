"""Accumulate gaze time separately for each confirmed person in a camera session."""
from dataclasses import dataclass
import math


MAX_AGE = 0.8  # measured detection latency is 0.2-0.5 s on the Pi 5
MAX_GAP = 0.65
ACQUISITION_GAP = 1.5
WAITING_IMAGE = '新しいカメラ画像を待っています'
STALE_IMAGE = 'カメラの判定が古くなりました'
HOLD_SECONDS = 2.0


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


@dataclass(frozen=True)
class Observation:
    session: str
    person: str
    stamp: float
    width: int
    height: int
    box: tuple

    @property
    def identity(self):
        return self.session, self.person

    def scaled_box(self, width, height):
        if abs(self.width / self.height - width / height) > .01:
            raise ValueError('カメラの縦横比と距離設定が一致しません')
        x, y, w, h = self.box
        return x * width / self.width, y * height / self.height, w * width / self.width, h * height / self.height


@dataclass(frozen=True)
class EmptyView:
    session: str
    stamp: float


def face_area(person):
    box = person.get('face_bbox_xywh')
    return box[2] * box[3] if isinstance(box, list) and len(box) == 4 and all(number(v) for v in box) else 0.


def observation(status, now, yaw_limit=45., pitch_limit=50., prefer=None):
    """Use the timestamp of inference input. Repeated HTTP polls do not count.

    Several people: keep the face ID being counted (prefer); otherwise take the biggest (nearest) face.
    """
    if not isinstance(status, dict) or status.get('fresh') is not True or status.get('detection_fresh') is not True:
        return None, WAITING_IMAGE
    session = status.get('session_id')
    stamp = status.get('detection_stamp')
    if not isinstance(session, str) or not 1 <= len(session) <= 40 or not number(stamp):
        return None, 'カメラの撮影時刻を確認できません'
    if not -.1 <= now - stamp <= MAX_AGE:
        return None, STALE_IMAGE
    people = status.get('people')
    if not isinstance(people, list):
        return None, '人物検出の結果を確認できません'
    if not people:
        return EmptyView(session, stamp), '人を探しています'
    if not all(isinstance(p, dict) for p in people):
        return None, '人物検出の結果を確認できません'
    confirmed = [p for p in people if p.get('identity_state') == 'confirmed'
                 and isinstance(p.get('person_id'), str) and 1 <= len(p['person_id']) <= 40]
    if not confirmed:
        return None, '同じ人か確認しています'
    person = next((p for p in confirmed if p['person_id'] == prefer), None) or max(confirmed, key=face_area)
    pid = person['person_id']
    yaw, pitch = person.get('head_yaw_deg'), person.get('head_pitch_deg')
    if not number(yaw) or not number(pitch) or abs(yaw) > yaw_limit or abs(pitch) > pitch_limit:
        return None, '顔がこちらを向くのを待っています'
    width, height = person.get('source_width'), person.get('source_height')
    box = person.get('face_bbox_xywh')
    if not (type(width) is int and type(height) is int and 0 < width <= 8192 and 0 < height <= 8192
            and isinstance(box, list) and len(box) == 4 and all(number(v) for v in box)):
        return None, '顔の位置を確認できません'
    x, y, w, h = box
    if not (0 <= x < x+w <= width and 0 <= y < y+h <= height):
        return None, '顔の位置が画像の範囲外です'
    return Observation(session, pid, stamp, width, height, tuple(box)), '顔の向きを確認中'


class Attention:
    def __init__(self):
        self.current = None
        self.totals = {}
        self.locked = None
        self.ended = False
        self.reason = '人を探しています'
        self.high_water = None
        self.waiting_image = False

    @property
    def seconds(self):
        return self.totals.get(self.current.person, 0.) if self.current else 0.

    def stop(self, reason):
        self.ended = True
        self.current = None
        self.reason = reason

    def reset(self, reason):
        if self.locked is not None:
            self.stop(reason)
        else:
            self.current = None
            self.reason = reason

    def expire(self, now):
        limit = MAX_AGE if self.locked is not None else ACQUISITION_GAP
        if self.current is not None and not -.1 <= now - self.current.stamp <= limit:
            self.reset('新しいカメラ判定が途切れました')

    def feed(self, seen, reason, now):
        if self.ended:
            return
        self.expire(now)
        if self.ended:
            return
        if not isinstance(seen, Observation):
            if self.locked is None and seen is None and reason in (WAITING_IMAGE, STALE_IMAGE):
                self.waiting_image = True
                return
            if self.locked is None:
                # Before the lock a short loss (gaze off, unconfirmed, several people) is bridged: the next frame
                # of the same person within ACQUISITION_GAP keeps counting. expire() ends a longer loss.
                self.reason = reason
                return
            self.reset(reason)
            return
        if self.high_water and seen.session == self.high_water.session and seen.stamp <= self.high_water.stamp:
            if seen.stamp < self.high_water.stamp or seen.identity != self.high_water.identity:
                self.reset('カメラ判定の順序が不正です')
            return
        if self.high_water and seen.session != self.high_water.session:
            self.totals.clear()
        self.high_water = seen
        if self.locked is not None and seen.identity != self.locked:
            self.stop('対象が変わりました')
            return
        previous = self.current
        gap = MAX_GAP if self.locked is not None else ACQUISITION_GAP
        interrupted = previous is None or previous.identity != seen.identity or seen.stamp - previous.stamp > gap
        if interrupted and self.locked is not None:
            self.stop('顔向きの連続確認が途切れました')
            return
        if not interrupted:
            elapsed = seen.stamp - previous.stamp
            if self.waiting_image:
                elapsed = min(elapsed, MAX_AGE)
            self.totals[seen.person] = self.totals.get(seen.person, 0.) + elapsed
        self.waiting_image = False
        self.current = seen
        self.reason = reason

    def ready(self, now, hold=HOLD_SECONDS):
        return (not self.ended and not self.waiting_image and self.current is not None
                and -.1 <= now - self.current.stamp <= MAX_AGE and self.seconds >= hold)

    def lock(self, now, hold=HOLD_SECONDS):
        self.expire(now)
        if not self.ready(now, hold):
            return False
        self.locked = self.current.identity
        return True


class LookAround:
    """Short turns with a pause between views, limited to two sweeps."""
    PULSES = ((-.20, .55), (.20, 1.10), (-.20, .55)) * 2
    EMPTY_SECONDS = .70
    PAUSE_SECONDS = 1.

    def __init__(self):
        self.empty = None
        self.since = None
        self.index = 0
        self.deadline = None
        self.pause_until = 0.

    @property
    def finished(self):
        return self.index == len(self.PULSES)

    def feed(self, frame):
        previous = self.empty
        if not isinstance(frame, EmptyView):
            self.empty = self.since = None
            return
        if previous is not None and frame.session == previous.session:
            if frame.stamp == previous.stamp:
                return
            if frame.stamp < previous.stamp:
                self.empty = self.since = None
                return
        if previous is None or frame.session != previous.session or frame.stamp - previous.stamp > MAX_GAP:
            self.since = frame.stamp
        self.empty = frame

    def ready(self, now):
        return (not self.finished and self.empty is not None
                and -.1 <= now - self.empty.stamp <= MAX_AGE
                and self.empty.stamp - self.since >= self.EMPTY_SECONDS)

    def interrupt(self):
        if self.deadline is not None:
            self.index += 1
            self.deadline = None

    def command(self, now):
        if self.deadline is not None and now >= self.deadline:
            self.interrupt()
            self.pause_until = now + self.PAUSE_SECONDS
        if self.finished or now < self.pause_until:
            return 0.
        angular, duration = self.PULSES[self.index]
        if self.deadline is None:
            self.deadline = now + duration
        return angular
