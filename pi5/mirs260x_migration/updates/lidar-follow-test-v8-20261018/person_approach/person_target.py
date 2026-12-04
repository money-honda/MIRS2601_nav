"""Camera/2-D laser association. Pure Python; never creates motor commands."""
from dataclasses import dataclass
import itertools
import json
import math


def number(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError('A finite number is required')
    return float(value)


def wrap(value):
    return math.atan2(math.sin(value), math.cos(value))


@dataclass(frozen=True)
class Configuration:
    calibrated: bool = False
    image_width: int = 640
    image_height: int = 480
    fx_px: float = 554.26
    cx_px: float = 320.
    camera_x_m: float = 0.
    camera_y_m: float = 0.
    camera_yaw_deg: float = 0.
    neutral_head_yaw_deg: float = 0.
    neutral_head_pitch_deg: float = 0.
    facing_limit_deg: float = 20.
    lock_duration_s: float = .6
    max_camera_age_s: float = .5
    max_scan_age_s: float = .5
    max_pair_skew_s: float = .2
    max_identity_age_s: float = .5
    bearing_gate_deg: float = 8.
    stand_off_m: float = 1.
    max_target_range_m: float = 8.
    max_person_speed_mps: float = 2.
    max_approach_speed_mps: float = .10
    frame_id: str = 'camera_front_optical'

    def __post_init__(self):
        if type(self.calibrated) is not bool:
            raise ValueError('calibrated must be boolean')
        if not all(type(v) is int and 1 <= v <= 8192 for v in (self.image_width, self.image_height)):
            raise ValueError('Invalid image dimensions')
        for name in self.__dataclass_fields__:
            if name not in ('calibrated', 'image_width', 'image_height', 'frame_id'):
                number(getattr(self, name))
        if not (10 < self.fx_px < 20000 and 0 <= self.cx_px <= self.image_width):
            raise ValueError('Invalid camera intrinsics')
        if not (.8 <= self.stand_off_m <= 2. and self.stand_off_m < self.max_target_range_m <= 12.):
            raise ValueError('Invalid stand-off or target range')
        if not (.03 <= self.max_approach_speed_mps <= .10 and .2 <= self.lock_duration_s <= 5.):
            raise ValueError('Invalid approach speed or lock duration')
        if not (1 <= self.facing_limit_deg <= 45 and 1 <= self.bearing_gate_deg <= 15):
            raise ValueError('Invalid angle limits')
        if not all(.02 <= v <= .5 for v in (self.max_camera_age_s, self.max_scan_age_s,
                                            self.max_pair_skew_s, self.max_identity_age_s)):
            raise ValueError('Freshness limits may not exceed half a second')
        if not (0 < self.max_person_speed_mps <= 3 and
                max(abs(self.camera_x_m), abs(self.camera_y_m)) <= 1.):
            raise ValueError('Invalid tracking or camera translation')
        if not self.frame_id or len(self.frame_id) > 100:
            raise ValueError('Invalid camera frame')

    @classmethod
    def load(cls, path):
        with open(path, encoding='utf-8-sig') as stream:
            data = json.load(stream)
        data.pop('_note', None)
        return cls(**data)


@dataclass(frozen=True)
class CameraTarget:
    source: str
    seq: int
    stamp: float
    identity_stamp: float
    detected: bool
    identity_confirmed: bool
    person_id: str | None
    bbox: tuple | None
    yaw: float
    pitch: float
    image_width: int
    image_height: int
    frame_id: str

    @classmethod
    def parse(cls, data):
        if not isinstance(data, dict) or data.get('version') != 1:
            raise ValueError('Unsupported camera packet')
        source, seq = data.get('source'), data.get('seq')
        if not isinstance(source, str) or not 1 <= len(source) <= 100:
            raise ValueError('Invalid source session')
        if type(seq) is not int or not 0 <= seq < 2**53:
            raise ValueError('Invalid sequence')
        detected, confirmed = data.get('detected'), data.get('identity_confirmed')
        if type(detected) is not bool or type(confirmed) is not bool:
            raise ValueError('Explicit detection and identity validity are required')
        pid = data.get('person_id')
        if pid is not None and (type(pid) not in (str, int) or not 1 <= len(str(pid)) <= 100):
            raise ValueError('Invalid person ID')
        width, height = data.get('image_width'), data.get('image_height')
        if not all(type(v) is int and 1 <= v <= 8192 for v in (width, height)):
            raise ValueError('Invalid image dimensions')
        frame = data.get('frame_id')
        if not isinstance(frame, str) or not frame or len(frame) > 100:
            raise ValueError('Invalid frame')
        bbox = data.get('bbox')
        if detected:
            if not isinstance(bbox, (list, tuple)) or len(bbox) != 4:
                raise ValueError('Detected face needs a rectangle')
            x, y, w, h = map(number, bbox)
            if min(x, y) < 0 or min(w, h) <= 0 or x+w > width or y+h > height:
                raise ValueError('Rectangle outside image')
            bbox = (x, y, w, h)
        else:
            bbox = None
        return cls(source, seq, number(data['stamp']), number(data['identity_stamp']),
                   detected, confirmed, None if pid is None else str(pid), bbox,
                   number(data['head_yaw_deg']), number(data['head_pitch_deg']), width, height, frame)

    def valid(self, now, config):
        if not -.1 <= now-self.stamp <= config.max_camera_age_s:
            raise ValueError('camera_stale_or_clock_error')
        if not self.detected or self.person_id is None:
            raise ValueError('target_not_visible')
        if not self.identity_confirmed or not -.1 <= self.stamp-self.identity_stamp <= config.max_identity_age_s:
            raise ValueError('identity_not_confirmed')
        if ((self.image_width, self.image_height) != (config.image_width, config.image_height)
                or self.frame_id != config.frame_id):
            raise ValueError('camera_calibration_mismatch')


def leg_centres(ranges, angle_min, increment, range_min, range_max, laser_pose, *, split_merged_legs=False):
    """Geometric leg candidates, not a learned or guaranteed human classifier."""
    if not 16 <= len(ranges) <= 20000:
        raise ValueError('Invalid scan size')
    for value in (angle_min, increment, range_min, range_max, *laser_pose):
        number(value)
    if increment == 0 or abs(increment)*len(ranges) > 2*math.pi+.1 or not 0 < range_min < range_max:
        raise ValueError('Invalid scan geometry')
    groups, current = [], []
    for i, distance in enumerate(ranges):
        valid = type(distance) in (int, float) and math.isfinite(distance) and range_min <= distance <= min(12., range_max)
        if not valid:
            if current: groups.append(current)
            current = []
            continue
        angle = angle_min+i*increment
        p = (distance*math.cos(angle), distance*math.sin(angle))
        if current and math.dist(p, current[-1]) > .12:
            groups.append(current)
            current = []
        current.append(p)
    if current: groups.append(current)
    full = abs(increment)*len(ranges) >= 2*math.pi-abs(increment)*2
    if full and len(groups) > 1 and math.dist(groups[0][0], groups[-1][-1]) <= .12:
        groups[0] = groups[-1]+groups[0]
        groups.pop()
    if split_merged_legs:
        groups = [part for group in groups for part in split_leg_pair(group)]
    result = []
    c, s = math.cos(laser_pose[2]), math.sin(laser_pose[2])
    for group in groups:
        if not 3 <= len(group) <= 150:
            continue
        # Bounding-box diagonal is a conservative size check for walls/table legs.
        width = math.hypot(max(p[0] for p in group)-min(p[0] for p in group),
                           max(p[1] for p in group)-min(p[1] for p in group))
        if not .05 <= width <= .28:
            continue
        x, y = (sum(p[k] for p in group)/len(group) for k in (0, 1))
        result.append((laser_pose[0]+c*x-s*y, laser_pose[1]+s*x+c*y))
    if len(result) > 80:
        raise ValueError('Too many leg hypotheses')
    return result


def split_leg_pair(group):
    """Split only an oversized cluster with one dominant physical gap.

    An evenly sampled wall or a broad solid object stays oversized. Both
    pieces must independently satisfy the original leg-size limits. This is
    an opt-in geometric hypothesis, never evidence of human identity.
    """
    def width(points):
        return math.hypot(max(p[0] for p in points)-min(p[0] for p in points),
                          max(p[1] for p in points)-min(p[1] for p in points))
    if not 6 <= len(group) <= 150 or not .28 < width(group) <= .65:
        return [group]
    gaps = sorted(((math.dist(a, b), i+1) for i, (a, b) in enumerate(zip(group, group[1:]))), reverse=True)
    gap, cut = gaps[0]
    if gap < max(.06, 2.5*gaps[1][0]):
        return [group]
    parts = [group[:cut], group[cut:]]
    if not all(3 <= len(part) <= 150 and .05 <= width(part) <= .28 for part in parts):
        return [group]
    centres = [tuple(sum(p[k] for p in part)/len(part) for k in (0, 1)) for part in parts]
    if not .12 <= math.dist(*centres) <= .65:
        return [group]
    return parts


def to_world(point, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (pose[0]+c*point[0]-s*point[1], pose[1]+s*point[0]+c*point[1])


def associate(camera, legs, config, pose, previous=None, dt=0.):
    u = camera.bbox[0]+camera.bbox[2]/2
    bearing = math.atan2(config.cx_px-u, config.fx_px)
    gate = math.radians(config.bearing_gate_deg)
    hypotheses = []
    for a, b in itertools.combinations(legs, 2):
        separation = math.dist(a, b)
        if not .12 <= separation <= .65:
            continue
        # Both legs should have comparable depth relative to the camera ray.
        heading = math.radians(config.camera_yaw_deg)+bearing
        if abs((a[0]-b[0])*math.cos(heading)+(a[1]-b[1])*math.sin(heading)) > .25:
            continue
        p = ((a[0]+b[0])/2, (a[1]+b[1])/2)
        distance = math.hypot(*p)
        if not .35 <= distance <= config.max_target_range_m:
            continue
        predicted = wrap(math.atan2(p[1]-config.camera_y_m, p[0]-config.camera_x_m)
                         - math.radians(config.camera_yaw_deg))
        error = abs(wrap(predicted-bearing))
        if error > gate:
            continue
        world = to_world(p, pose)
        if previous is not None and math.dist(world, previous) > .15+config.max_person_speed_mps*max(0., dt):
            continue
        score = error + (math.dist(world, previous)*.1 if previous else 0.)
        hypotheses.append((score, p, world))
    hypotheses.sort()
    distinct = []
    for h in hypotheses:
        if all(math.dist(h[1], old[1]) > .25 for old in distinct):
            distinct.append(h)
    if not distinct:
        raise ValueError('no_matching_leg_pair')
    if len(distinct) > 1 and distinct[1][0]-distinct[0][0] < math.radians(3.):
        raise ValueError('ambiguous_person_legs')
    return distinct[0][1], distinct[0][2]


class TargetTracker:
    def __init__(self, config):
        self.config = config
        self.armed = False
        self.locked_id = None
        self.source = None
        self.last_key = None
        self.last_camera = None
        self.last_scan_stamp = None
        self.previous = None
        self.candidate = None
        self.candidate_since = None
        self.candidate_frames = 0

    def arm(self):
        self.__init__(self.config)
        self.armed = True

    def stop(self, reason='stopped'):
        self.armed = False
        return {'state': 'stopped', 'reason': reason, 'person_id': self.locked_id, 'goal': None}

    def update(self, camera, legs, scan_stamp, pose, now):
        if not self.armed:
            return {'state': 'idle', 'reason': 'not_armed', 'person_id': self.locked_id, 'goal': None}
        try:
            camera.valid(now, self.config)
            for value in (*pose, scan_stamp, now): number(value)
            if not -.1 <= now-scan_stamp <= self.config.max_scan_age_s:
                raise ValueError('scan_stale_or_clock_error')
            if abs(camera.stamp-scan_stamp) > self.config.max_pair_skew_s:
                raise ValueError('camera_scan_time_mismatch')
            if self.source is not None and camera.source != self.source:
                raise ValueError('camera_session_changed')
            if self.last_key is not None and camera.seq < self.last_key:
                raise ValueError('camera_replay')
            if camera.seq == self.last_key and camera != self.last_camera:
                raise ValueError('camera_sequence_reused')
            if self.last_scan_stamp is not None and scan_stamp < self.last_scan_stamp:
                raise ValueError('scan_replay')
            fresh = camera.seq != self.last_key
            self.source = camera.source
            self.last_key = camera.seq
            self.last_camera = camera
            if self.locked_id is not None and camera.person_id != self.locked_id:
                raise ValueError('locked_person_changed')
            if self.locked_id is None and camera.person_id != self.candidate:
                # A person not yet selected must not inherit another candidate's trajectory.
                self.previous = None
            dt = scan_stamp-self.last_scan_stamp if self.last_scan_stamp is not None else 0.
            point, world = associate(camera, legs, self.config, pose, self.previous, dt)
            self.previous, self.last_scan_stamp = world, scan_stamp
            if self.locked_id is None:
                facing = (abs(wrap(math.radians(camera.yaw-self.config.neutral_head_yaw_deg)))
                          <= math.radians(self.config.facing_limit_deg) and
                          abs(wrap(math.radians(camera.pitch-self.config.neutral_head_pitch_deg)))
                          <= math.radians(self.config.facing_limit_deg))
                if not facing:
                    self.candidate = None
                    self.candidate_since = None
                    self.candidate_frames = 0
                    return {'state': 'waiting_facing', 'reason': 'not_facing_robot', 'goal': None}
                if self.candidate != camera.person_id:
                    self.candidate, self.candidate_since, self.candidate_frames = camera.person_id, camera.stamp, 0
                if fresh: self.candidate_frames += 1
                if camera.stamp-self.candidate_since < self.config.lock_duration_s or self.candidate_frames < 3:
                    return {'state': 'acquiring', 'reason': 'confirming_same_person', 'goal': None}
                self.locked_id = camera.person_id
            distance = math.hypot(*point)
            if distance <= self.config.stand_off_m+.10:
                self.armed = False
                return {'state': 'arrived', 'reason': 'stand_off_reached', 'person_id': self.locked_id,
                        'distance_m': distance, 'target_map': list(world), 'goal': None}
            ratio = (distance-self.config.stand_off_m)/distance
            goal = to_world((point[0]*ratio, point[1]*ratio), pose)
            return {'state': 'tracking', 'reason': 'target_matched', 'person_id': self.locked_id,
                    'distance_m': distance, 'target_map': list(world), 'goal': list(goal)}
        except (ValueError, TypeError) as error:
            return self.stop(str(error))
