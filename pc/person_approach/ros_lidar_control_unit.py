"""Actual follow methods with deterministic I/O; no ROS init or network."""
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch
from lidar_follow_navigation import LidarFollowNavigation
import lidar_follow_navigation as implementation
from lidar_person_tracker import LidarConfiguration, LidarPersonTracker


class Fake(LidarFollowNavigation):
    def __init__(self):
        self.config = LidarConfiguration(); self.tracker = LidarPersonTracker(self.config); self.tracker.arm()
        self.tracker.track_id = 'lidar-test'
        self.publisher = None; self.finish_at = None; self.arm_at = 100.; self.progress_at = 100.
        self.result = {'state': 'tracking'}; self.matched_stamp = 100.
        self.pose = self.localized_pose = self.progress_pose = {'x':0., 'y':0., 'a':0.}
        self.preview_command = (0., 0.); self.follow_plan_at = 0.; self.plan_goal = None
        self.count_publishers = lambda topic:1
        self.clock_now = 100.
        self.enable_motion = False
        self.get_clock = lambda:NS(now=lambda:NS(nanoseconds=int(self.clock_now*1e9)))
        self.observations = lambda:(self.pose, [(2., -.18), (2., .18)], (0., 0., 0.), self.clock_now)
        self.pause_calls = 0
    def pause(self, message=''):
        self.pause_calls += 1


class Tests(unittest.TestCase):
    def prepared_enable(self):
        robot = Fake()
        robot.ready = lambda:robot.pose
        robot.count_publishers = lambda topic:1 if topic == '/scan' else 0
        return robot

    def enable_reply(self, robot):
        return robot.on_enable_motion(None, NS(success=False, message=''))

    def test_explicit_enable_keeps_current_track_without_creating_publisher_in_handler(self):
        robot = self.prepared_enable()
        self.assertTrue(self.enable_reply(robot).success)
        self.assertTrue(robot.enable_motion and robot.motion_from_service)
        self.assertEqual(robot.tracker.track_id, 'lidar-test')
        self.assertIsNone(robot.publisher)

    def test_enable_needs_armed_target(self):
        robot = self.prepared_enable(); robot.tracker.stop()
        self.assertFalse(self.enable_reply(robot).success)
        self.assertFalse(robot.enable_motion)

    def test_enable_rejects_stale_target(self):
        robot = self.prepared_enable(); robot.clock_now = 100.51
        self.assertFalse(self.enable_reply(robot).success)
        self.assertFalse(robot.enable_motion)

    def test_enable_rejects_visibility_wait(self):
        robot = self.prepared_enable(); robot.result = {'state':'waiting_visibility'}
        self.assertFalse(self.enable_reply(robot).success)
        self.assertFalse(robot.enable_motion)

    def test_enable_rejects_other_command_source(self):
        robot = self.prepared_enable(); robot.count_publishers = lambda topic:1
        self.assertFalse(self.enable_reply(robot).success)
        self.assertFalse(robot.enable_motion)

    def test_enable_rejects_unready_sensors(self):
        robot = self.prepared_enable()
        def fail(): raise ValueError('sensors missing')
        robot.ready = fail
        self.assertFalse(self.enable_reply(robot).success)
        self.assertFalse(robot.enable_motion)

    def test_enable_can_wait_at_standoff_but_cannot_publish_motion_from_hold(self):
        robot = self.prepared_enable(); robot.result = {'state':'holding'}
        self.assertTrue(self.enable_reply(robot).success)
        with self.assertRaises(ValueError): robot.validate_target()

    def test_service_started_session_returns_to_preview_after_terminal_stop(self):
        robot = self.prepared_enable(); self.assertTrue(self.enable_reply(robot).success)
        robot.finish('cancelled', 'stop')
        self.assertFalse(robot.enable_motion or robot.motion_from_service or robot.tracker.armed)

    def test_last_output_check_needs_fresh_matched_scan(self):
        robot = Fake(); robot.validate_target()
        robot.clock_now = 100.51
        with self.assertRaises(ValueError): robot.validate_target()
        robot.clock_now = 100.; robot.tracker.stop()
        with self.assertRaises(ValueError): robot.validate_target()

    def test_another_velocity_publisher_is_rejected_before_creating_one(self):
        robot = Fake()
        with self.assertRaisesRegex(ValueError, '別の走行'): robot.start_motion(robot.pose, 100.)
        self.assertIsNone(robot.publisher)

    def test_120_seconds_blocked_does_not_get_reset_by_target_updates(self):
        robot = Fake(); robot.clock_now = 220.
        robot.tracker.update = lambda *args:{'state':'tracking', 'goal':[1.,0.]}
        with patch.object(implementation.time, 'monotonic', return_value=220.):
            with self.assertRaisesRegex(ValueError, '2分間'): robot.follow_tick()
        self.assertEqual(robot.progress_at, 100.)

    def test_intentional_distance_hold_does_not_expire_blocked_watchdog(self):
        robot = Fake(); robot.clock_now = 400.
        robot.tracker.update = lambda *args:{'state':'holding', 'goal':None}
        with patch.object(implementation.time, 'monotonic', return_value=400.): robot.follow_tick()
        self.assertTrue(robot.tracker.armed); self.assertEqual(robot.progress_at, 400.)
        self.assertEqual(robot.pause_calls, 1)

    def test_session_still_has_twenty_minute_limit(self):
        robot = Fake(); robot.clock_now = 1301.
        with patch.object(implementation.time, 'monotonic', return_value=1301.):
            with self.assertRaisesRegex(ValueError, '20分'): robot.follow_tick()

    def test_preview_allows_time_for_human_instruction_response(self):
        robot = Fake(); robot.tracker.track_id = None
        robot.tracker.update = lambda *args:{'state':'acquiring','reason':'confirm_leg_pair_movement'}
        with patch.object(implementation.time, 'monotonic', return_value=120.): robot.follow_tick()
        self.assertTrue(robot.tracker.armed); self.assertIsNone(robot.publisher)
        self.assertEqual(robot.state, 'acquiring')

    def test_preview_still_expires_after_sixty_seconds(self):
        robot = Fake(); robot.tracker.track_id = None
        with patch.object(implementation.time, 'monotonic', return_value=160.1):
            with self.assertRaisesRegex(ValueError, '60秒'): robot.follow_tick()

    def test_motion_acquisition_limit_remains_fifteen_seconds(self):
        robot = Fake(); robot.enable_motion = True; robot.tracker.track_id = None
        with patch.object(implementation.time, 'monotonic', return_value=115.1):
            with self.assertRaisesRegex(ValueError, '15秒'): robot.follow_tick()

    def test_brief_visibility_gap_zeros_output_and_invalidates_last_motion_match(self):
        robot=Fake();robot.tracker.update=lambda *args:{'state':'waiting_visibility','reason':'temporary_leg_occlusion','goal':None}
        with patch.object(implementation.time,'monotonic',return_value=100.):robot.follow_tick()
        self.assertEqual(robot.state,'waiting_visibility');self.assertIsNone(robot.matched_stamp)
        self.assertTrue(robot.tracker.armed);self.assertIsNone(robot.publisher)
        self.assertEqual(robot.preview_command,(0.,0.))
        with self.assertRaises(ValueError):robot.validate_target()

    def test_arrival_keeps_same_track_armed_but_error_disarms(self):
        robot = Fake(); robot.finish('arrived', 'arrived')
        self.assertTrue(robot.tracker.armed); self.assertTrue(robot.tracker.holding)
        self.assertEqual(robot.pause_calls, 1)
        robot.finish('error', 'sensor missing')
        self.assertFalse(robot.tracker.armed); self.assertIsNone(robot.matched_stamp)
        self.assertEqual(robot.result['state'], 'stopped')

    def test_preview_blocked_path_waits_without_disarming_or_velocity_publisher(self):
        robot = Fake(); robot.enable_motion = False
        robot.goal = robot.plan_goal = [1., 0.]
        robot.path = [[0.,0.],[1.,0.]]; robot.index = 1
        robot.make_grid = lambda *args:object()
        robot.tracker.update = lambda *args:{'state':'tracking', 'goal':[1.,0.]}
        with patch.object(implementation.time, 'monotonic', return_value=100.):
            with patch.object(implementation, 'follow', side_effect=ValueError('blocked')):
                robot.follow_tick()
        self.assertTrue(robot.tracker.armed); self.assertIsNone(robot.publisher)
        self.assertEqual(robot.state, 'waiting_path'); self.assertEqual(robot.preview_command, (0., 0.))

    def test_successful_idle_scan_clears_old_transform_wait_message(self):
        robot = Fake(); robot.tracker.stop(); robot.state = 'idle'; robot.message = 'old transform wait'
        robot.follow_tick()
        self.assertNotEqual(robot.message, 'old transform wait')
        self.assertFalse(robot.tracker.armed); self.assertIsNone(robot.publisher)


if __name__ == '__main__': unittest.main()
