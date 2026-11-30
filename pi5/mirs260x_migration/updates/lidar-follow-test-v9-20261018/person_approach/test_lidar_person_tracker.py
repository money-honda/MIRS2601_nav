from dataclasses import replace
import math
import unittest
from lidar_person_tracker import LidarConfiguration, LidarPersonTracker, person_candidates
from lidar_follow_demo import acquire, evaluate, run_demo


def legs(point):
    return [(point[0], point[1]-.18), (point[0], point[1]+.18)]


class LidarTests(unittest.TestCase):
    def setUp(self):
        self.config = LidarConfiguration()
        self.tracker = LidarPersonTracker(self.config)

    def lock(self):
        self.tracker.arm()
        for i in range(13):
            result = self.tracker.update(legs((2., -.15+i*.025)), 100.+i*.1, (0., 0., 0.), 100.+i*.1)
        self.assertEqual(result['state'], 'tracking', result)
        return result

    def test_without_start_never_locks(self):
        result = evaluate(self.tracker, 100.)
        self.assertEqual(result['state'], 'idle'); self.assertIsNone(result['goal'])

    def test_stationary_leg_shaped_furniture_never_locks(self):
        self.tracker.arm()
        for i in range(60): result = evaluate(self.tracker, 100.+i*.1)
        self.assertIsNone(self.tracker.track_id); self.assertEqual(result['state'], 'acquiring')

    def test_confirmed_movement_locks_one_track(self):
        result = self.lock()
        self.assertTrue(result['track_id'].startswith('lidar-'))
        self.assertGreater(result['distance_m'], 1.)
        self.assertAlmostEqual(math.dist(result['target_map'], result['goal']), 1.)

    def test_robot_motion_cannot_make_static_pair_look_like_moving_person(self):
        self.tracker.arm()
        for i in range(30):
            x = i*.01; now = 100.+i*.1
            result = self.tracker.update(legs((2.-x, 0.)), now, (x, 0., 0.), now)
        self.assertIsNone(self.tracker.track_id); self.assertEqual(result['state'], 'acquiring')

    def test_only_front_acquisition_and_ignore_own_nearby_supports(self):
        for point in ((-2., 0.), (1., 2.), (.3, 0.), (4., 0.)):
            self.tracker.arm()
            result = self.tracker.update(legs(point), 100., (0., 0., 0.), 100.)
            self.assertEqual(result['state'], 'waiting_target', (point, result))

    def test_multiple_people_do_not_select_nearest_automatically(self):
        self.tracker.arm()
        for i in range(12):
            now = 100.+i*.1
            result = self.tracker.update(legs((2., -.4))+legs((2.5, .5)), now, (0., 0., 0.), now)
        self.assertEqual(result['reason'], 'multiple_candidates'); self.assertIsNone(self.tracker.track_id)

    def test_one_moving_pair_can_be_selected_with_static_furniture_in_front(self):
        self.tracker.arm()
        for i in range(13):
            now = 100.+i*.1
            result = self.tracker.update(legs((1.7, -.4+i*.025))+legs((2.7, .6)), now, (0.,0.,0.), now)
        self.assertEqual(result['state'], 'tracking', result)
        self.assertAlmostEqual(result['target_map'][0], 1.7)

    def test_two_moving_pairs_are_not_selected(self):
        self.tracker.arm()
        for i in range(13):
            now = 100.+i*.1
            result = self.tracker.update(legs((1.7, -.6+i*.025))+legs((2.7, .4+i*.025)), now, (0.,0.,0.), now)
        self.assertIsNone(self.tracker.track_id)
        self.assertEqual(result['reason'], 'multiple_moving_candidates')

    def test_acquisition_cannot_combine_motion_of_different_pairs(self):
        self.tracker.arm()
        for i in range(20):
            now = 100.+i*.1
            result = self.tracker.update(legs((1.7 if i%2 else 2.7, -.4 if i%2 else .5)), now, (0.,0.,0.), now)
        self.assertIsNone(self.tracker.track_id)

    def test_raw_scan_with_stationary_leg_pair_and_moving_person(self):
        self.tracker.arm()
        for i in range(13):
            result = evaluate(self.tracker, 100.+i*.1, people=((1.7,-.4+i*.025),(2.7,.6)))
        self.assertEqual(result['state'], 'tracking', result)
        self.assertAlmostEqual(result['target_map'][0], 1.7, delta=.10)

    def test_a_moving_midpoint_with_one_static_leg_cannot_lock(self):
        self.tracker.arm()
        for i in range(25):
            t=100.+i*.1
            result=self.tracker.update([(2.,-.2),(2.,.1+min(.3,i*.02))],t,(0.,0.,0.),t)
        self.assertIsNone(self.tracker.track_id, result)

    def test_two_moving_legs_are_selected_with_a_third_static_return(self):
        self.tracker.arm()
        selected=False
        for i in range(25):
            t=100.+i*.1; move=min(.3,i*.025)
            points=[(2.6-move,-.33-move),(2.62-move,-.13-move),(2.58,-.91)]
            result=self.tracker.update(points,t,(0.,0.,0.),t)
            if result.get('track_id'):selected=True
            self.assertNotEqual(result['state'],'stopped',result)
        self.assertTrue(selected,result)
        self.assertAlmostEqual(result['target_map'][0],2.31,delta=.01)
        self.assertAlmostEqual(result['target_map'][1],-.53,delta=.01)

    def test_oppositely_moving_legs_do_not_form_a_coherent_person(self):
        self.tracker.arm()
        for i in range(20):
            t=100.+i*.1; move=min(.2,i*.015)
            result=self.tracker.update([(2.-move,-.18),(2.+move,.18)],t,(0.,0.,0.),t)
        self.assertIsNone(self.tracker.track_id,result)

    def test_three_coherently_moving_legs_still_require_disambiguation(self):
        self.tracker.arm()
        for i in range(20):
            t=100.+i*.1; move=min(.3,i*.025)
            result=self.tracker.update([(2.,-.25+move),(2.,move),(2.,.25+move)],t,(0.,0.,0.),t)
        self.assertIsNone(self.tracker.track_id,result)

    def test_duplicate_scans_do_not_satisfy_acquisition(self):
        self.tracker.arm()
        for i in range(5):
            result = self.tracker.update(legs((2., 0.)), 100., (0., 0., 0.), 100.+i*.1)
        self.assertEqual(self.tracker.frames, 1); self.assertIsNone(self.tracker.track_id)

    def test_modified_duplicate_or_reverse_stamp_stops(self):
        self.tracker.arm(); self.tracker.update(legs((2., 0.)), 100., (0., 0., 0.), 100.)
        result = self.tracker.update(legs((2., .1)), 100., (0., 0., 0.), 100.1)
        self.assertEqual(result['reason'], 'scan_stamp_reused')
        self.tracker.arm(); self.tracker.update(legs((2., 0.)), 100., (0., 0., 0.), 100.)
        self.assertEqual(self.tracker.update(legs((2., 0.)), 99.9, (0., 0., 0.), 100.)['reason'], 'scan_time_reversed')

    def test_expired_future_and_long_gap_stops(self):
        for stamp, now in ((99., 100.), (101., 100.)):
            self.tracker.arm()
            self.assertEqual(self.tracker.update(legs((2., 0.)), stamp, (0., 0., 0.), now)['state'], 'stopped')
        self.lock()
        self.assertEqual(self.tracker.update(legs((2., .15)), 102., (0., 0., 0.), 102.)['reason'], 'scan_gap')

    def test_lost_target_never_replaced_without_rearm(self):
        track_id = self.lock()['track_id']
        result = self.tracker.update([], 101.3, (0., 0., 0.), 101.3)
        self.assertEqual(result['state'], 'waiting_visibility'); self.assertIsNone(result['goal'])
        result = self.tracker.update([], 101.71, (0., 0., 0.), 101.71)
        self.assertEqual(result['reason'], 'target_lost')
        result = self.tracker.update(legs((2., .15)), 101.8, (0., 0., 0.), 101.8)
        self.assertEqual(result['state'], 'idle'); self.assertEqual(result['track_id'], track_id)

    def test_large_position_jump_stops(self):
        self.lock()
        result = self.tracker.update(legs((3., .15)), 101.3, (0., 0., 0.), 101.3)
        self.assertEqual(result['state'], 'waiting_visibility'); self.assertIsNone(result['goal'])
        result = self.tracker.update(legs((3., .15)), 101.71, (0., 0., 0.), 101.71)
        self.assertEqual(result['state'], 'stopped')

    def test_crossing_leg_candidates_stop_instead_of_changing_track(self):
        original = self.lock()['track_id']
        ambiguous = legs((2., .15))+legs((2.15, .15))
        result = self.tracker.update(ambiguous, 101.3, (0., 0., 0.), 101.3)
        self.assertEqual(result['reason'], 'target_association_ambiguous'); self.assertEqual(result['track_id'], original)

    def test_one_leg_is_not_enough_to_acquire_or_keep_target(self):
        self.tracker.arm()
        result = self.tracker.update([(2., .1)], 100., (0., 0., 0.), 100.)
        self.assertEqual(result['state'], 'waiting_target')
        self.lock()
        result=self.tracker.update([(2., .1)], 101.3, (0., 0., 0.), 101.3)
        self.assertEqual(result['state'],'waiting_visibility');self.assertIsNone(result['goal'])
        self.assertEqual(self.tracker.update([(2., .1)], 101.71, (0., 0., 0.), 101.71)['reason'],'target_lost')

    def test_brief_leg_occlusion_recovers_same_id_only_after_both_legs_return(self):
        track_id=self.lock()['track_id']
        result=self.tracker.update([(2.,.1)],101.3,(0.,0.,0.),101.3)
        self.assertEqual(result['state'],'waiting_visibility');self.assertIsNone(result['goal'])
        result=self.tracker.update(legs((2.05,.15)),101.5,(0.,0.,0.),101.5)
        self.assertEqual(result['state'],'tracking');self.assertEqual(result['track_id'],track_id)

    def test_repeated_missing_scan_does_not_extend_visibility_wait(self):
        self.lock()
        self.tracker.update([],101.3,(0.,0.,0.),101.3)
        result=self.tracker.update([],101.3,(0.,0.,0.),101.71)
        self.assertEqual(result['state'],'stopped');self.assertEqual(result['reason'],'target_lost')

    def test_ambiguous_return_during_visibility_wait_stops(self):
        self.lock();self.tracker.update([],101.3,(0.,0.,0.),101.3)
        result=self.tracker.update(legs((2.,.15))+legs((2.15,.15)),101.4,(0.,0.,0.),101.4)
        self.assertEqual(result['state'],'stopped');self.assertEqual(result['reason'],'target_association_ambiguous')

    def test_hold_then_resume_same_track_with_hysteresis(self):
        track_id = self.lock()['track_id']; stamp = 101.2
        for x in (1.8, 1.6, 1.4, 1.2, 1.05):
            stamp += .1
            result = self.tracker.update(legs((x, .15)), stamp, (0., 0., 0.), stamp)
        self.assertEqual(result['state'], 'holding'); self.assertTrue(self.tracker.armed)
        for x in (1.18, 1.25):
            stamp += .1
            result = self.tracker.update(legs((x, .15)), stamp, (0., 0., 0.), stamp)
            self.assertEqual(result['state'], 'holding')
        stamp += .1
        result = self.tracker.update(legs((1.35, .15)), stamp, (0., 0., 0.), stamp)
        self.assertEqual(result['state'], 'tracking'); self.assertEqual(result['track_id'], track_id)

    def test_motion_evidence_must_persist_not_be_one_noisy_frame(self):
        self.tracker.arm()
        for i in range(20):
            y = .18 if i%3 == 0 else 0.; now = 100.+i*.1
            result = self.tracker.update(legs((2., y)), now, (0., 0., 0.), now)
        self.assertIsNone(self.tracker.track_id)

    def test_map_rotation_is_accounted_for(self):
        candidates = person_candidates(legs((2., 0.)), (3., 4., math.pi/2), self.config)
        self.assertEqual(len(candidates), 1)
        self.assertAlmostEqual(candidates[0]['map'][0], 3.); self.assertAlmostEqual(candidates[0]['map'][1], 6.)

    def test_invalid_parameters_and_nonfinite_inputs_rejected(self):
        for change in ({'max_speed_mps': .3}, {'stand_off_m': .1}, {'max_scan_age_s': 2.}, {'acquisition_motion_m': 0.}):
            with self.assertRaises(ValueError): replace(self.config, **change)
        self.tracker.arm()
        self.assertEqual(self.tracker.update([(float('nan'), 0.), (2., .2)], 100., (0., 0., 0.), 100.)['state'], 'stopped')

    def test_offline_follow_demo_reaches_holds_twice_without_camera(self):
        result = run_demo()
        self.assertGreaterEqual(result['holding_count'], 2)
        self.assertGreaterEqual(result['minimum_person_centre_distance_m'], 1.)
        self.assertTrue(result['same_track_maintained'])


if __name__ == '__main__': unittest.main()
