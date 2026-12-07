from queue import Queue
from threading import Event
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from approach_v2 import controller_class
from attention import observation
from test_attention import SearchLegacy, metadata


class ApproachV2Tests(unittest.TestCase):
    def setUp(self):
        self.packets = Queue()
        self.node = controller_class(NS(GazeApproach=SearchLegacy), NS(Request=NS, Response=NS))(
            NS(image_width=1280, image_height=720), None, self.packets, Event())

    def frame(self, stamp, person='P01'):
        self.packets.put(observation(metadata(stamp, person), stamp))
        self.node.now = stamp
        self.node.control()

    def acquire(self):
        self.node.allow_range = True
        for frame in range(9):
            self.frame(100. + frame * .25)
        self.assertTrue(self.node.armed)
        self.assertFalse(self.node.motion_active)

    def test_wait_for_lidar_then_stop_without_automatic_restart(self):
        for frame in range(10):
            self.frame(100. + frame * .25)
        self.assertEqual(self.node.stage, 'LiDAR確認')
        self.assertFalse(self.node.armed)
        self.node.allow_range = True
        self.frame(102.5)
        self.frame(102.75)
        self.assertEqual(self.node.moves.count('forward'), 1)

        self.frame(103., person='P02')
        self.frame(103.25)
        self.assertEqual(self.node.state, 'error')
        self.assertEqual(self.node.moves[-1], 'zero')
        self.assertEqual(self.node.moves.count('forward'), 1)

    def test_interruption_before_lock_restarts_confirmation(self):
        self.node.allow_range = True
        for frame in range(8):
            self.frame(100. + frame * .25)
        self.packets.put((None, '人物確認が途切れました'))
        self.node.control()
        self.frame(102.)
        self.frame(102.25)
        self.assertFalse(self.node.armed)
        self.assertEqual(self.node.attention.seconds, .25)

    def test_waiting_between_camera_frames_does_not_reset_confirmation(self):
        self.node.allow_range = True
        self.frame(100.)
        for index in range(1, 9):
            stamp = 100. + index * .25
            self.packets.put((None, '新しいカメラ画像を待っています'))
            self.node.now = stamp - .1
            self.node.control()
            self.assertFalse(self.node.armed)
            self.frame(stamp)
        self.assertTrue(self.node.armed)

    def test_confirmed_standoff_during_start_is_preserved(self):
        self.acquire()

        def at_standoff(node, _request, response):
            node.finish('at_standoff', '停止距離に達しました')
            response.success = False
            response.message = '走行不要'
            return response

        with patch.object(SearchLegacy, 'start', at_standoff):
            self.frame(102.25)
        self.assertEqual(self.node.state, 'at_standoff')
        self.assertNotIn('forward', self.node.moves)

    def test_look_away_pauses_before_lock_but_stops_during_approach(self):
        self.node.allow_range = True
        for frame in range(7):
            self.frame(100. + frame * .25)

        def look_away(stamp):
            row = metadata(stamp)
            row['people'][0]['head_yaw_deg'] = 60
            self.packets.put(observation(row, stamp))
            self.node.now = stamp
            self.node.control()

        look_away(101.75)
        self.frame(102.)
        self.assertEqual(self.node.attention.seconds, 1.5)
        self.assertFalse(self.node.armed)
        self.frame(102.25)
        self.frame(102.50)
        self.assertTrue(self.node.armed)
        self.frame(102.75)
        self.assertTrue(self.node.motion_active)
        look_away(103.)
        self.assertFalse(self.node.motion_active)
        self.assertEqual(self.node.state, 'error')

    def test_obstacle_during_motion_ends_attempt(self):
        self.acquire()
        self.frame(102.25)

        def blocked(node):
            node.zero()
            node.state = 'waiting_obstacle'
            node.message = '進路に障害物があります'

        with patch.object(SearchLegacy, 'control', blocked):
            self.frame(102.5)
        self.assertEqual(self.node.state, 'error')
        self.assertIn('進路に障害物', self.node.message)
        self.assertFalse(self.node.motion_active)
