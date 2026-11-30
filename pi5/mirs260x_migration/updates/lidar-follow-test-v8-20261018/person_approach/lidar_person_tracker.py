"""Camera-free, motion-confirmed leg-pair tracking. No ROS or motor I/O.

This is a geometric person candidate tracker, not face recognition or a trained
human classifier. Ambiguous association ends the run rather than changing IDs.
"""
from dataclasses import dataclass
import itertools
import json
import math
import uuid
from person_target import number, to_world


@dataclass(frozen=True)
class LidarConfiguration:
    stand_off_m: float = 1.
    hold_margin_m: float = .10
    resume_margin_m: float = .30
    max_speed_mps: float = .10
    acquisition_range_min_m: float = .8
    acquisition_range_max_m: float = 3.
    acquisition_half_angle_deg: float = 30.
    acquisition_duration_s: float = .8
    acquisition_motion_m: float = .15
    max_target_range_m: float = 5.
    max_person_speed_mps: float = 1.5
    max_scan_age_s: float = .5
    ambiguity_margin_m: float = .15
    max_leg_occlusion_s: float = .5

    def __post_init__(self):
        for name in self.__dataclass_fields__: number(getattr(self, name))
        if not (.8 <= self.stand_off_m <= 2. and .03 <= self.max_speed_mps <= .10):
            raise ValueError('Invalid following distance or speed')
        if not (0 < self.hold_margin_m < self.resume_margin_m <= .5):
            raise ValueError('Invalid hold/resume hysteresis')
        if not (.6 <= self.acquisition_range_min_m < self.acquisition_range_max_m <= self.max_target_range_m <= 8.):
            raise ValueError('Invalid target range')
        if not (5 <= self.acquisition_half_angle_deg <= 45 and .4 <= self.acquisition_duration_s <= 5.
                and .10 <= self.acquisition_motion_m <= .5):
            raise ValueError('Invalid acquisition rule')
        if not (.1 <= self.max_scan_age_s <= .5 and .2 <= self.max_person_speed_mps <= 2.
                and .1 <= self.ambiguity_margin_m <= .3 and .1 <= self.max_leg_occlusion_s <= .5):
            raise ValueError('Invalid freshness or association limits')

    @classmethod
    def load(cls, path):
        with open(path, encoding='utf-8-sig') as stream: data = json.load(stream)
        data.pop('_note', None)
        return cls(**data)


def person_candidates(legs, pose, config):
    if len(legs) > 80 or len(pose) != 3:
        raise ValueError('Invalid candidate input size')
    for value in (*pose, *(v for leg in legs for v in leg)): number(value)
    if any(len(leg) != 2 for leg in legs): raise ValueError('Invalid leg point')
    result = []
    for ia, ib in itertools.combinations(range(len(legs)), 2):
        a, b = legs[ia], legs[ib]
        separation = math.dist(a, b)
        if not .12 <= separation <= .65: continue
        point = ((a[0]+b[0])/2, (a[1]+b[1])/2)
        distance = math.hypot(*point)
        if not .35 <= distance <= config.max_target_range_m: continue
        # Reject pairs mostly along the viewing ray (e.g. unrelated foreground/background legs).
        radial_separation = abs((a[0]-b[0])*point[0]+(a[1]-b[1])*point[1])/distance
        if radial_separation > .40: continue
        result.append({'body': list(point), 'map': list(to_world(point, pose)),
                       'distance_m': distance, 'legs': [ia, ib]})
    return result


class LidarPersonTracker:
    def __init__(self, config):
        self.config = config
        self.armed = False
        self.track_id = None
        self.previous = None
        self.velocity = (0., 0.)
        self.last_stamp = None
        self.last_signature = None
        self.last_match_stamp = None
        self.occluded = False
        self.anchor = None
        self.candidate_since = None
        self.frames = self.motion_frames = 0
        self.acquisition_tracks = []
        self.acquisition_leg_tracks = []
        self.holding = False
        self.last_result = {'state': 'idle', 'reason': 'not_armed', 'goal': None, 'track_id': None}

    def arm(self):
        self.__init__(self.config)
        self.armed = True

    def stop(self, reason='operator_stop'):
        self.armed = False
        self.last_result = {'state': 'stopped', 'reason': reason, 'goal': None, 'track_id': self.track_id}
        return self.last_result

    def reset_candidate(self):
        self.previous = self.anchor = self.candidate_since = None
        self.frames = self.motion_frames = 0
        self.acquisition_tracks = []
        self.acquisition_leg_tracks = []

    def motion_histories(self, points, old, stamp, gate):
        """Continue histories only for mutual, unambiguous spatial matches."""
        distances = [[math.dist(p, t['point']) for t in old] for p in points]
        histories = []
        for i, point in enumerate(points):
            nearest = sorted((d, j) for j, d in enumerate(distances[i]))
            history = None
            if nearest and nearest[0][0] <= gate and (len(nearest) == 1 or nearest[1][0]-nearest[0][0] >= .05):
                j = nearest[0][1]
                reverse = sorted((distances[k][j], k) for k in range(len(points)))
                if reverse[0][1] == i and (len(reverse) == 1 or reverse[1][0]-reverse[0][0] >= .05):
                    history = dict(old[j])
            if history is None:
                history = {'point': list(point), 'anchor': list(point),
                           'since': stamp, 'frames': 0, 'motion_frames': 0}
            history['point'] = list(point)
            history['frames'] += 1
            moved = math.dist(history['point'], history['anchor']) >= self.config.acquisition_motion_m
            history['motion_frames'] = history['motion_frames']+1 if moved else 0
            histories.append(history)
        return histories

    def motion_confirmed(self, history, stamp):
        return (stamp-history['since'] >= self.config.acquisition_duration_s
                and history['frames'] >= 4 and history['motion_frames'] >= 3)

    def acquire_candidate(self, eligible, stamp, dt, legs, pose):
        """Require two independently moving, coherent legs, not just a midpoint.

        A moving leg paired with an unrelated static return must not compete
        with the person's two moving legs. Multiple credible pairs still wait.
        """
        if len(eligible) > 64:
            self.reset_candidate()
            self.last_result = {'state': 'waiting_target', 'reason': 'too_many_candidates', 'goal': None, 'track_id': None}
            return None
        gate = .12+self.config.max_person_speed_mps*min(.5, max(0., dt))
        self.acquisition_leg_tracks = self.motion_histories(
            [to_world(p, pose) for p in legs], self.acquisition_leg_tracks, stamp, gate)
        histories = self.motion_histories([p['map'] for p in eligible], self.acquisition_tracks, stamp, gate)
        self.acquisition_tracks = histories
        self.frames = max((t['frames'] for t in histories), default=0)
        confirmed = []
        for i, (candidate, history) in enumerate(zip(eligible, histories)):
            if not self.motion_confirmed(history, stamp): continue
            a, b = [self.acquisition_leg_tracks[k] for k in candidate['legs']]
            if not all(self.motion_confirmed(t, stamp) for t in (a, b)): continue
            da = [a['point'][k]-a['anchor'][k] for k in (0, 1)]
            db = [b['point'][k]-b['anchor'][k] for k in (0, 1)]
            alignment = sum(da[k]*db[k] for k in (0, 1))/(math.hypot(*da)*math.hypot(*db))
            if alignment >= .5 and math.dist(da, db) <= .25: confirmed.append(i)
        if len(confirmed) == 1:
            return eligible[confirmed[0]]
        reason = 'multiple_moving_candidates' if len(confirmed) > 1 else (
            'multiple_candidates' if len(eligible) > 1 else 'confirm_leg_pair_movement' if eligible else 'no_candidate')
        self.last_result = {'state': 'acquiring' if len(eligible) == 1 else 'waiting_target',
                            'reason': reason, 'goal': None, 'track_id': None}
        if len(eligible) == 1: self.last_result['candidate_map'] = list(eligible[0]['map'])
        return None

    def update(self, legs, stamp, pose, now):
        if not self.armed:
            return {'state': 'idle', 'reason': 'not_armed', 'goal': None, 'track_id': self.track_id}
        try:
            number(stamp); number(now)
            if not -.1 <= now-stamp <= self.config.max_scan_age_s:
                raise ValueError('scan_stale_or_clock_error')
            if self.occluded and now-self.last_match_stamp > self.config.max_leg_occlusion_s:
                raise ValueError('target_lost')
            candidates = person_candidates(legs, pose, self.config)
            signature = (tuple(tuple(p) for p in legs), tuple(pose))
            if self.last_stamp is not None and stamp < self.last_stamp:
                raise ValueError('scan_time_reversed')
            if stamp == self.last_stamp:
                if signature != self.last_signature: raise ValueError('scan_stamp_reused')
                return self.last_result
            dt = stamp-self.last_stamp if self.last_stamp is not None else 0.
            if self.last_stamp is not None and dt > self.config.max_scan_age_s:
                raise ValueError('scan_gap')
            self.last_stamp, self.last_signature = stamp, signature
            if self.track_id is None:
                eligible = [p for p in candidates
                            if self.config.acquisition_range_min_m <= p['distance_m'] <= self.config.acquisition_range_max_m
                            and abs(math.atan2(p['body'][1], p['body'][0])) <= math.radians(self.config.acquisition_half_angle_deg)]
                candidate = self.acquire_candidate(eligible, stamp, dt, legs, pose)
                if candidate is None: return self.last_result
                world = candidate['map']
                self.previous = list(world)
                self.acquisition_tracks = []
                self.acquisition_leg_tracks = []
                self.track_id = 'lidar-'+uuid.uuid4().hex[:8]
                self.velocity = (0., 0.)
            else:
                match_dt = stamp-self.last_match_stamp
                predicted = (self.previous[0]+self.velocity[0]*match_dt, self.previous[1]+self.velocity[1]*match_dt)
                gate = min(.65, .18+self.config.max_person_speed_mps*max(0., match_dt))
                matches = sorted((math.dist(p['map'], predicted), i) for i, p in enumerate(candidates)
                                 if math.dist(p['map'], predicted) <= gate)
                if not matches:
                    if now-self.last_match_stamp > self.config.max_leg_occlusion_s: raise ValueError('target_lost')
                    self.occluded = True
                    self.last_result = {'state': 'waiting_visibility', 'reason': 'temporary_leg_occlusion',
                                        'goal': None, 'track_id': self.track_id}
                    return self.last_result
                if len(matches) > 1 and matches[1][0]-matches[0][0] < self.config.ambiguity_margin_m:
                    raise ValueError('target_association_ambiguous')
                candidate = candidates[matches[0][1]]
                world = candidate['map']
                if match_dt <= 0 or math.dist(world, self.previous) > .12+self.config.max_person_speed_mps*match_dt:
                    raise ValueError('target_position_jump')
                measured = ((world[0]-self.previous[0])/match_dt, (world[1]-self.previous[1])/match_dt)
                norm = math.hypot(*measured)
                scale = min(1., self.config.max_person_speed_mps/max(norm, 1e-9))
                self.velocity = tuple(.35*measured[k]*scale+.65*self.velocity[k] for k in (0, 1))
                self.previous = list(world)
            self.last_match_stamp = stamp
            self.occluded = False
            distance = candidate['distance_m']
            if self.holding:
                if distance >= self.config.stand_off_m+self.config.resume_margin_m:
                    self.holding = False
            elif distance <= self.config.stand_off_m+self.config.hold_margin_m:
                self.holding = True
            body = candidate['body']
            ratio = max(0., (distance-self.config.stand_off_m)/distance)
            goal = None if self.holding else list(to_world((body[0]*ratio, body[1]*ratio), pose))
            self.last_result = {'state': 'holding' if self.holding else 'tracking',
                                'reason': 'maintaining_distance' if self.holding else 'same_lidar_track',
                                'track_id': self.track_id, 'target_map': list(world),
                                'distance_m': distance, 'goal': goal}
            return self.last_result
        except (ValueError, TypeError) as error:
            return self.stop(str(error))
