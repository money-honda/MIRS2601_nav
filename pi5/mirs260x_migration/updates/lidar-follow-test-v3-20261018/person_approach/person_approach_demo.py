"""Offline scan -> camera association -> standing target approach simulation."""
import math
from person_target import CameraTarget, Configuration, TargetTracker, leg_centres
from synthetic_scene import camera_packet, laser_ranges


def evaluate(tracker, config, now, pose=(0., 0., 0.), people=((2., 0.),), **camera_changes):
    camera = CameraTarget.parse(camera_packet(now, config, person=people[0], pose=pose, **camera_changes))
    ranges = laser_ranges(people, pose)
    legs = leg_centres(ranges, -math.pi, 2*math.pi/len(ranges), .05, 20., (0., 0., 0.))
    return tracker.update(camera, legs, now, pose, now)


def run_demo():
    config = Configuration()  # Hypothetical camera; no motion output exists in this process.
    tracker = TargetTracker(config); tracker.arm()
    pose = (0., 0., 0.); transitions = []; previous = None
    for step in range(300):
        now = 100.+step*.1
        result = evaluate(tracker, config, now, pose)
        if result['state'] != previous:
            transitions.append({'time_s': round(step*.1, 1), **result})
            previous = result['state']
        if result['state'] == 'arrived': break
        if result['state'] == 'stopped': raise AssertionError(result)
        if result['state'] == 'tracking':
            # Kinematic illustration only. Actual ROS driving uses the existing planner/guard.
            pose = (pose[0]+.10*.1, pose[1], 0.)
    assert result['state'] == 'arrived', result
    checks = []
    for name, changes in [('target_changed', {'person_id': '99'}),
                          ('target_lost', {'detected': False, 'bbox': None}),
                          ('unconfirmed_identity', {'identity_confirmed': False}),
                          ('old_camera', {'stamp': 99., 'identity_stamp': 99.})]:
        candidate = TargetTracker(config); candidate.arm()
        for step in range(9): evaluate(candidate, config, 100.+step*.1)
        stopped = evaluate(candidate, config, 101., **changes)
        assert stopped['state'] == 'stopped', stopped
        checks.append({'scenario': name, 'state': stopped['state'], 'reason': stopped['reason']})
    return {'mode': 'offline_synthetic_no_camera_no_ROS_no_motor_output',
            'transitions': transitions, 'robot_travel_m': round(pose[0], 3),
            'true_person_distance_m': round(2.-pose[0], 3), 'stop_checks': checks}
