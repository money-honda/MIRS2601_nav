"""Camera-free synthetic scans: acquire, approach, wait, resume, wait again."""
import math
from lidar_person_tracker import LidarConfiguration, LidarPersonTracker
from person_target import leg_centres, wrap
from synthetic_scene import laser_ranges


def evaluate(tracker, now, person=(2., 0.), pose=(0., 0., 0.), people=None):
    ranges = laser_ranges((person,) if people is None else people, pose)
    legs = leg_centres(ranges, -math.pi, 2*math.pi/len(ranges), .05, 20., (0., 0., 0.), split_merged_legs=True)
    return tracker.update(legs, now, pose, now)


def acquire(tracker, start=100., x=2.):
    tracker.arm()
    for i in range(13): result = evaluate(tracker, start+i*.1, (x, -.15+.025*i))
    assert result['state'] == 'tracking', result
    return result


def run_demo():
    config = LidarConfiguration()
    tracker = LidarPersonTracker(config); tracker.arm()
    pose = (0., 0., 0.)
    transitions = []; previous = None; holds = 0; last_id = None
    minimum_distance = math.inf
    for i in range(500):
        t = i*.1
        # A small side step to confirm motion; later walk slowly away then stop.
        person = (2.+min(.65, max(0., t-17.)*.08), -.15+min(.30, t*.25))
        result = evaluate(tracker, 100.+t, person, pose)
        if result['state'] != previous:
            transitions.append({'time_s': round(t, 1), **result}); previous = result['state']
            if previous == 'holding': holds += 1
        if result['state'] == 'stopped': raise AssertionError(result)
        if result.get('track_id') is not None:
            if last_id is not None: assert result['track_id'] == last_id
            last_id = result['track_id']
        v = w = 0.
        if result['state'] == 'tracking':
            goal = result['goal']
            error = wrap(math.atan2(goal[1]-pose[1], goal[0]-pose[0])-pose[2])
            w = max(-.25, min(.25, .9*error)) if abs(error) >= .02 else 0.
            v = config.max_speed_mps if abs(error) <= .25 else 0.
        pose = (pose[0]+v*math.cos(pose[2])*.1, pose[1]+v*math.sin(pose[2])*.1, pose[2]+w*.1)
        minimum_distance = min(minimum_distance, math.dist(pose[:2], person))
        if holds >= 2 and t > 30.: break
    assert holds >= 2, transitions
    assert minimum_distance >= 1., minimum_distance
    checks = []
    candidate = LidarPersonTracker(config)
    acquire(candidate)
    paused = evaluate(candidate, 101.3, people=())
    assert paused['state'] == 'waiting_visibility' and paused['goal'] is None
    lost = evaluate(candidate, 101.71, people=())
    assert lost['state'] == 'stopped'
    checks.append({'scenario': 'lost_target', 'reason': lost['reason']})
    candidate = LidarPersonTracker(config); candidate.arm()
    for i in range(30): stationary = evaluate(candidate, 100.+i*.1)
    assert candidate.track_id is None
    checks.append({'scenario': 'stationary_chair_like_pair', 'state': stationary['state'], 'selected': False})
    return {'mode': 'offline_lidar_only_no_camera_no_ROS_no_motor_output',
            'transitions': transitions, 'same_track_maintained': last_id is not None,
            'holding_count': holds, 'minimum_person_centre_distance_m': minimum_distance,
            'robot_final_pose': list(pose), 'stop_checks': checks}
