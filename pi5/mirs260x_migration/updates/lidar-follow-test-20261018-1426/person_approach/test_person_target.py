import math
import unittest
from dataclasses import replace
from person_target import CameraTarget, Configuration, TargetTracker, associate, leg_centres, to_world
from person_approach_demo import evaluate, run_demo
from synthetic_scene import camera_packet, laser_ranges


class PersonTests(unittest.TestCase):
    def setUp(self):
        self.config = Configuration()
        self.tracker = TargetTracker(self.config)

    def lock(self):
        self.tracker.arm()
        for i in range(9): result = evaluate(self.tracker, self.config, 100.+i*.1)
        self.assertEqual(result['state'], 'tracking', result)

    def test_default_never_selects_without_arm(self):
        result = evaluate(self.tracker, self.config, 100.)
        self.assertEqual(result['state'], 'idle'); self.assertIsNone(result['goal'])

    def test_realistic_rays_produce_two_legs_but_walls_do_not(self):
        rays = laser_ranges()
        legs = leg_centres(rays, -math.pi, 2*math.pi/len(rays), .05, 20., (0., 0., 0.))
        self.assertEqual(len(legs), 2)
        self.assertTrue(all(abs(p[0]-2.) < .08 for p in legs))
        rays = laser_ranges(people=())
        self.assertEqual(leg_centres(rays, -math.pi, 2*math.pi/len(rays), .05, 20., (0., 0., 0.)), [])

    def test_laser_extrinsic_transform(self):
        rays = laser_ranges()
        plain = leg_centres(rays, -math.pi, 2*math.pi/len(rays), .05, 20., (0., 0., 0.))
        transformed = leg_centres(rays, -math.pi, 2*math.pi/len(rays), .05, 20., (.2, .3, math.pi/2))
        for a, b in zip(plain, transformed):
            self.assertAlmostEqual(b[0], .2-a[1]); self.assertAlmostEqual(b[1], .3+a[0])

    def test_invalid_rays_do_not_become_legs(self):
        for rays in ([float('nan')]*360, [float('inf')]*360, [0.]*360):
            self.assertEqual(leg_centres(rays, -math.pi, math.pi/180, .05, 20., (0., 0., 0.)), [])

    def test_facing_hold_requires_distinct_frames(self):
        self.tracker.arm()
        for i in range(5):
            result = evaluate(self.tracker, self.config, 100.+i*.04, seq=1, stamp=100., identity_stamp=100.)
            self.assertEqual(result['state'], 'acquiring')
        self.assertIsNone(self.tracker.locked_id)
        for i in range(1, 9): result = evaluate(self.tracker, self.config, 100.16+i*.1, seq=1+i)
        self.assertEqual(result['state'], 'tracking')

    def test_not_facing_prevents_lock(self):
        self.tracker.arm()
        for i in range(12): result = evaluate(self.tracker, self.config, 100.+i*.1, head_yaw_deg=70.)
        self.assertEqual(result['state'], 'waiting_facing'); self.assertIsNone(self.tracker.locked_id)

    def test_head_angle_is_only_initial_selection_rule(self):
        self.lock()
        self.assertEqual(evaluate(self.tracker, self.config, 101., head_yaw_deg=60.)['state'], 'tracking')

    def test_new_person_can_be_selected_before_any_id_is_locked(self):
        self.tracker.arm()
        evaluate(self.tracker, self.config, 100., people=((2., 0.),), head_yaw_deg=70.)
        for i in range(1, 10):
            result = evaluate(self.tracker, self.config, 100.+i*.1, people=((3., 0.),), person_id='8')
        self.assertEqual(result['state'], 'tracking', result)
        self.assertEqual(self.tracker.locked_id, '8')

    def test_goal_is_one_metre_before_person(self):
        self.lock()
        result = evaluate(self.tracker, self.config, 101.)
        self.assertAlmostEqual(result['target_map'][0]-result['goal'][0], 1., places=3)
        self.assertAlmostEqual(result['goal'][1], 0., places=3)

    def test_camera_offset_and_robot_rotation_in_world(self):
        config = replace(self.config, camera_x_m=.2, camera_y_m=.1, camera_yaw_deg=10.)
        pose = (3., 4., math.pi/2)
        camera = CameraTarget.parse(camera_packet(100., config, person=(3., 6.), pose=pose))
        p, world = associate(camera, [(2., -.18), (2., .18)], config, pose)
        self.assertAlmostEqual(world[0], 3.); self.assertAlmostEqual(world[1], 6.)

    def test_select_correct_of_side_by_side_people(self):
        camera = CameraTarget.parse(camera_packet(100., self.config, person=(3., .6)))
        legs = [(3., y) for y in (.42, .78, -.42, -.78)]
        point, _ = associate(camera, legs, self.config, (0., 0., 0.))
        self.assertAlmostEqual(point[1], .6)

    def test_ambiguous_same_bearing_never_picks_nearest(self):
        camera = CameraTarget.parse(camera_packet(100., self.config))
        with self.assertRaisesRegex(ValueError, 'ambiguous'):
            associate(camera, [(2., -.18), (2., .18), (4., -.18), (4., .18)], self.config, (0., 0., 0.))

    def test_robot_movement_does_not_look_like_person_jump(self):
        self.lock()
        for i in range(1, 6):
            result = evaluate(self.tracker, self.config, 100.8+i*.1, pose=(.05*i, 0., 0.))
            self.assertEqual(result['state'], 'tracking', result)

    def test_person_position_jump_stops(self):
        self.lock()
        result = evaluate(self.tracker, self.config, 100.9, people=((4., 0.),))
        self.assertEqual(result['state'], 'stopped'); self.assertIn('no_matching', result['reason'])

    def test_changed_id_and_camera_restart_stop_without_new_lock(self):
        for change in ({'person_id': 'different'}, {'source': 'restarted'}):
            self.lock()
            result = evaluate(self.tracker, self.config, 101., **change)
            self.assertEqual(result['state'], 'stopped'); self.assertEqual(self.tracker.locked_id, '7')
            self.assertEqual(evaluate(self.tracker, self.config, 101.1)['state'], 'idle')

    def test_missing_identity_and_frame_loss_stop(self):
        for change in ({'identity_confirmed': False}, {'identity_stamp': 99.}, {'detected': False, 'bbox': None}):
            self.lock()
            self.assertEqual(evaluate(self.tracker, self.config, 101., **change)['state'], 'stopped')

    def test_stale_future_or_camera_scan_mismatch_stop(self):
        for change in ({'stamp': 99.}, {'stamp': 102.}, {'stamp': 100.7, 'identity_stamp': 100.7}):
            self.lock()
            self.assertEqual(evaluate(self.tracker, self.config, 101., **change)['state'], 'stopped')

    def test_replayed_sequence_and_changed_duplicate_stop(self):
        self.lock()
        self.assertEqual(evaluate(self.tracker, self.config, 100.9, seq=1)['reason'], 'camera_replay')
        self.lock()
        self.assertEqual(evaluate(self.tracker, self.config, 100.9, seq=100800)['reason'], 'camera_sequence_reused')

    def test_arrival_does_not_resume_when_person_moves_away(self):
        self.lock()
        for i in range(1, 50):
            result = evaluate(self.tracker, self.config, 100.8+i*.1, pose=(.02*i, 0., 0.))
            if result['state'] == 'arrived': break
        self.assertEqual(result['state'], 'arrived')
        self.assertEqual(evaluate(self.tracker, self.config, 106., people=((3., 0.),))['state'], 'idle')

    def test_invalid_packet_dimensions_numbers_and_bbox_rejected(self):
        for change in ({'stamp': float('nan')}, {'identity_confirmed': 1}, {'seq': True},
                       {'bbox': [-1., 0., 20., 20.]}, {'bbox': [0., 0., 999., 20.]}):
            with self.assertRaises(ValueError): CameraTarget.parse(camera_packet(100., self.config, **change))

    def test_calibration_mismatch_stops(self):
        for change in ({'image_width': 800}, {'frame_id': 'unknown_camera'}):
            self.lock()
            self.assertEqual(evaluate(self.tracker, self.config, 101., **change)['state'], 'stopped')

    def test_configuration_cannot_remove_standoff_or_raise_preview_speed(self):
        for change in ({'stand_off_m': .3}, {'max_approach_speed_mps': .3},
                       {'max_camera_age_s': 20.}, {'fx_px': float('nan')}, {'calibrated': 'yes'}):
            with self.assertRaises(ValueError): replace(self.config, **change)

    def test_offline_demo_completes_and_preserves_distance(self):
        result = run_demo()
        self.assertGreaterEqual(result['true_person_distance_m'], 1.)
        self.assertLessEqual(result['true_person_distance_m'], 1.2)
        self.assertEqual(len(result['stop_checks']), 4)


if __name__ == '__main__': unittest.main()
