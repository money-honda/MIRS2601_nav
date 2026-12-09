from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import unittest
from queue import Queue
from threading import Event, Thread
from types import SimpleNamespace as NS
from unittest.mock import patch

from attention import Attention, HOLD_SECONDS, LookAround, Observation, observation
from ros_trial import controller_class, trial_over
from camera_entry import SFACE_THREADS, add_face_threads, add_face_tracking, face_jpeg, nearest_face
from stress_node import StressServer, StressWindow, check_url, upload
from stress_server_tls import FIXED_BASELINE, fixed_baseline, keep_alive, keep_order
import cv2
import numpy
import ros_trial
ros_trial.MOTOR_CHECK = False  # tests cover the floor-run path; the bench mode only lifts its stops
ros_trial.HD_NO_STOP = False


def metadata(stamp, person='P01', session='camera'):
    return dict(fresh=True, detection_fresh=True, session_id=session, detection_stamp=stamp,
                people=[dict(person_id=person, identity_state='confirmed',
                             head_yaw_deg=15, head_pitch_deg=10, source_width=1280, source_height=720,
                             face_bbox_xywh=[600, 160, 80, 90])])


class NoStopTests(unittest.TestCase):
    def test_hd_prints_errors_and_keeps_driving(self):
        import io
        from contextlib import redirect_stdout
        sent = []
        class Legacy(SimulatedLegacy):
            def create_subscription(self, *_args):
                pass
        node = controller_class(NS(GazeApproach=Legacy, base=NS(Twist=lambda: NS(linear=NS(x=0.), angular=NS(z=0.)))),
                                NS(Request=NS, Response=NS), stress_type=object)(NS(image_width=1280, image_height=720), None, Queue())
        node.armed = node.motion_active = True
        node.output = (.1, .2)
        node.publisher = NS(publish=sent.append)
        out = io.StringIO()
        ros_trial.HD_NO_STOP = True
        try:
            with redirect_stdout(out):
                node.finish('error', 'LiDAR tracking is stale')
                node.finish('error', 'LiDAR tracking is stale')  # repeated within STOP_LOG_SECONDS: printed once
                node.attention.current = None
                node.verdict = (('s', 'P01'), node.clock(), False)
                self.assertTrue(node.stress_passed(node.clock()))  # HD: approach whatever the stress
        finally:
            ros_trial.HD_NO_STOP = False
        self.assertFalse(node.stress_passed(node.clock()))  # no face in view: no crash
        self.assertTrue(node.armed and node.motion_active)
        self.assertEqual(out.getvalue().count('[停止エラー(無視)] LiDAR tracking is stale'), 1)
        self.assertEqual([(m.linear.x, m.angular.z) for m in sent], [(.1, .2), (.1, .2)])
        node.attention.stop('カメラの判定が古くなりました')
        node.resume_search = False
        node.publisher = None
        self.assertFalse(trial_over(node))  # armed: a camera fault does not end the run
        node.armed = False
        self.assertTrue(trial_over(node))


class GuardLatchTests(unittest.TestCase):
    def test_latched_guard_is_reported_once_with_release_hint(self):
        import io
        from contextlib import redirect_stdout

        class Legacy(SimulatedLegacy):
            def on_guard(self, message):
                self.guard = json.loads(message.data)

            def count_publishers(self, topic):
                return 1
        node = controller_class(NS(GazeApproach=Legacy), NS(Request=NS, Response=NS))(
            NS(image_width=1280, image_height=720), None, Queue())
        node.guard = {'latched': False, 'reason': 'clear', 'scan_age_s': .1}
        out = io.StringIO()
        with redirect_stdout(out):
            for _ in range(3):
                node.on_guard(NS(data=json.dumps({'latched': True, 'scan_age_s': .8})))
        self.assertEqual(out.getvalue().count('make release'), 1)
        self.assertIn('scan_stale', out.getvalue())
        node.guard = {'latched': False}
        node.command_seen = (ros_trial.time.monotonic() - 1., 0., .5)
        with redirect_stdout(out):
            node.on_guard(NS(data=json.dumps({'latched': True, 'scan_age_s': .1, 'filtered_scan_healthy': True})))
        self.assertIn('command_stale', out.getvalue())
        node.guard = None
        with redirect_stdout(out):
            node.on_guard(NS(data=json.dumps({'latched': True})))
        self.assertIn('開始前から', out.getvalue())


class StressSettingsTests(unittest.TestCase):
    def test_settings_file_fills_stress_options_but_command_line_wins(self):
        import os
        import tempfile
        from pathlib import Path
        from run import apply_stress_settings
        with tempfile.TemporaryDirectory() as folder:
            token = Path(folder, 'stress.token')
            token.write_text('secret\n')
            values = dict(stress_url='https://example:8443/', stress_ca='~/cert.pem', stress_token_file=str(token))
            with patch.dict(os.environ, clear=True):
                args = NS(stress_url=None, skip_stress=False, stress_ca=None)
                apply_stress_settings(args, values)
                self.assertEqual((args.stress_url, os.environ['STRESS_TOKEN']), ('https://example:8443/', 'secret'))
                self.assertEqual(args.stress_ca, Path('~/cert.pem').expanduser())
            given = NS(stress_url='https://other/', skip_stress=False, stress_ca=None)
            apply_stress_settings(given, values)
            self.assertEqual(given.stress_url, 'https://other/')
            skipped = NS(stress_url=None, skip_stress=True, stress_ca=None)
            apply_stress_settings(skipped, values)
            self.assertIsNone(skipped.stress_url)


class StressTargetTests(unittest.TestCase):
    def node(self, require_high):
        class Legacy(SimulatedLegacy):
            def create_subscription(self, *_args):
                pass
        factory = controller_class(NS(GazeApproach=Legacy), NS(Request=NS, Response=NS),
                                   stress_type=object, require_high=require_high)
        node = factory(NS(image_width=1280, image_height=720), None, Queue())
        node.attention.current = observation(metadata(100., 'A'), 100.)[0]
        return node

    def verdict(self, person, high):
        return NS(data=json.dumps(dict(session='camera', person=person, stamp=100., high=high)))

    def test_low_stress_is_approached_only_when_not_required(self):
        strict, relaxed = self.node(True), self.node(False)
        for node in (strict, relaxed):
            node.on_stress(self.verdict('A', False))
        self.assertFalse(strict.stress_passed(101.))
        self.assertTrue(relaxed.stress_passed(101.))

    def test_only_the_measured_face_is_approached(self):
        node = self.node(False)
        node.on_stress(self.verdict('B', True))
        self.assertFalse(node.stress_passed(101.))           # A is counted, B was measured

    def test_verdict_starts_the_approach_before_the_gaze_total(self):
        relaxed, strict = self.node(False), self.node(True)
        for node in (relaxed, strict):
            node.allow_range = True
            node.on_stress(self.verdict('A', False))
            node.advance(100.2)                             # gaze total 0 s: not yet
            self.assertIsNone(node.attention.locked)
            node.attention.totals['A'] = 1.
            node.last_preview = 0.
            node.advance(100.2)                             # 1 s of gaze is enough with a verdict
        self.assertEqual(relaxed.attention.locked, ('camera', 'A'))
        self.assertIsNone(strict.attention.locked)           # low stress with require_high: keep waiting

    def test_measured_face_is_preferred_among_several_people(self):
        node = self.node(False)
        node.attention.current = None
        node.on_stress(self.verdict('B', False))
        self.assertEqual(node.preferred_person, 'B')


class SeveralPeopleTests(unittest.TestCase):
    def view(self, *people, prefer=None):
        row = dict(metadata(100.), people=[dict(metadata(100., person)['people'][0], face_bbox_xywh=box)
                                           for person, box in people])
        return observation(row, 100., prefer=prefer)

    def test_biggest_face_is_taken_instead_of_waiting(self):
        seen, _ = self.view(('A', [100, 100, 40, 50]), ('B', [600, 160, 80, 90]))
        self.assertEqual(seen.person, 'B')

    def test_the_face_id_being_counted_is_kept(self):
        seen, _ = self.view(('A', [100, 100, 40, 50]), ('B', [600, 160, 80, 90]), prefer='A')
        self.assertEqual(seen.person, 'A')

    def test_unconfirmed_bystander_is_ignored(self):
        row = dict(metadata(100., 'A'))
        row['people'].append(dict(row['people'][0], person_id='X', identity_state='candidate',
                                  face_bbox_xywh=[0, 0, 300, 300]))
        self.assertEqual(observation(row, 100.)[0].person, 'A')

    def test_face_crop_takes_nearest_confirmed_face(self):
        row = metadata(100., 'A')['people'][0]
        people = [dict(row, face_bbox_xywh=[0, 0, 40, 50]), dict(row, person_id='B'),
                  dict(row, person_id='X', identity_state='candidate', face_bbox_xywh=[0, 0, 300, 300])]
        self.assertEqual(nearest_face(people)['person_id'], 'B')
        self.assertIsNone(nearest_face(people[2:]))


class GateTests(unittest.TestCase):
    def setUp(self):
        self.gate = Attention()

    def feed(self, stamp, person='P01', **extra):
        row = metadata(stamp, person)
        row.update(extra)
        self.gate.feed(*observation(row, stamp), stamp)

    def sequence(self, start=100., step=.25, frames=21):
        for i in range(frames):
            self.feed(start + step * i)

    def test_exactly_two_seconds(self):
        self.sequence(frames=8)
        self.assertFalse(self.gate.lock(101.75))
        self.feed(102.)
        self.assertTrue(self.gate.lock(102.))

    def test_view_repeated_in_http_does_not_advance(self):
        self.feed(100.)
        for i in range(1, 100):
            now = 100. + .06 * i
            self.gate.feed(*observation(metadata(100.), now), now)
        self.assertFalse(self.gate.lock(now))

    def test_identity_switch_restarts_timer(self):
        self.sequence(frames=20)
        self.feed(105., 'P02')
        self.assertEqual(self.gate.seconds, 0.)
        self.assertFalse(self.gate.lock(105.))

    def test_face_away_and_multi_person_are_bridged(self):
        self.sequence(frames=8)
        row = metadata(102.)
        row['people'][0]['head_yaw_deg'] = 46.
        self.gate.feed(*observation(row, 102.), 102.)
        self.assertFalse(self.gate.lock(102.))
        row = metadata(102.25)
        row['people'] += metadata(102.25, 'P02')['people']
        self.gate.feed(*observation(row, 102.25), 102.25)
        self.feed(102.50)  # losses of 0.5 s in total are counted as continued looking
        self.assertEqual(self.gate.seconds, 2.5)
        self.assertTrue(self.gate.lock(102.50))

    def test_gap_replay_and_reconnect(self):
        self.sequence(frames=20)
        self.feed(106.5)
        self.assertEqual(self.gate.seconds, 4.75)
        self.feed(105.50)
        self.assertIsNone(self.gate.current)
        self.sequence(start=106)
        self.feed(111.25, session_id='other-camera')
        self.assertEqual(self.gate.seconds, 0.)

    def test_after_lock_loss_ends_trial(self):
        self.sequence()
        self.gate.feed(None, '新しいカメラ画像を待っています', 105.6)
        self.assertFalse(self.gate.lock(105.6))
        self.feed(106.2)
        self.assertTrue(self.gate.lock(106.2))
        self.gate.expire(107.1)
        self.assertTrue(self.gate.ended)

    def test_after_lock_stale_frame_ends_trial(self):
        self.sequence()
        self.assertTrue(self.gate.lock(105.))
        self.gate.expire(105.9)
        self.assertTrue(self.gate.ended)
        self.sequence(start=106)
        self.assertFalse(self.gate.lock(111.))


class SimulatedLegacy:
    def __init__(self, config, settings, enable_motion, obstacle_stop):
        assert enable_motion and obstacle_stop
        self.config = config
        self.now = 100.
        self.state = 'idle'
        self.armed = False
        self.motion_active = False
        self.publisher = None
        self.allow_range = False
        self.moves = []

    def clock(self):
        return self.now

    def preview(self, request, response):
        assert self.body_box == self.target.body_box
        response.success = self.allow_range
        response.message = 'distance unavailable'
        if response.success:
            self.armed = True
            self.state = 'preview'
        return response

    def start(self, request, response):
        self.started = float('inf')
        self.motion_active = True
        self.state = 'approaching'
        self.message = 'approaching'
        response.success = True
        return response

    def finish(self, state, message):
        self.motion_active = False
        self.armed = False
        self.state = state
        self.message = message
        self.moves.append('zero')

    def zero(self):
        self.moves.append('zero')

    def control(self):
        if self.motion_active:
            self.moves.append('forward')


class DecisionTests(unittest.TestCase):
    def test_range_gate_and_face_loss_stop_same_cycle(self):
        factory = controller_class(NS(GazeApproach=SimulatedLegacy), NS(Request=NS, Response=NS))
        packets = Queue()
        node = factory(NS(image_width=1280, image_height=720), None, packets)
        for i in range(21):
            now = 100. + i * .25
            packets.put(observation(metadata(now), now))
            node.now = now
            node.control()
        self.assertEqual(node.moves, [])
        self.assertNotEqual(node.start(None, NS()).success, True)
        node.allow_range = True
        for now in (105.25, 105.50):
            packets.put(observation(metadata(now), now))
            node.now = now
            node.control()
        self.assertEqual(node.moves, ['forward'])
        packets.put((None, 'look away'))
        node.now += .25
        node.control()
        self.assertEqual(node.moves, ['forward', 'zero'])
        packets.put(observation(metadata(node.now + .25), node.now + .25))
        node.now += .25
        node.control()
        self.assertEqual(node.moves, ['forward', 'zero', 'forward'])
        node.started = float('-inf')
        packets.put((None, 'look away'))
        node.control()
        self.assertTrue(node.resume_search)
        self.assertFalse(node.motion_active)
        node.control()
        self.assertFalse(node.attention.ended)


    def test_camera_dropout_between_lock_and_start_waits(self):
        # Field log 2026-12-07: one stale camera reply right after the lock ended the attempt before moving.
        factory = controller_class(NS(GazeApproach=SimulatedLegacy), NS(Request=NS, Response=NS))
        packets = Queue()
        node = factory(NS(image_width=1280, image_height=720), None, packets)
        node.allow_range = True
        now = 100.
        while not node.attention.locked:
            packets.put(observation(metadata(now), now))
            node.now = now
            node.control()
            now += .25
        self.assertTrue(node.armed and not node.motion_active)
        packets.put((None, '新しいカメラ画像を待っています'))
        node.now += .25
        node.control()
        self.assertTrue(node.armed)
        self.assertNotIn('forward', node.moves)
        packets.put(observation(metadata(node.now + .25), node.now + .25))
        node.now += .25
        node.control()
        node.control()
        self.assertIn('forward', node.moves)
        node.started = float('-inf')  # grace expired while still lost: stop and search again
        packets.put((None, 'look away'))
        node.control()
        self.assertTrue(node.resume_search)
        self.assertFalse(node.armed)


    def test_fake_approach_arrives_without_ranging_or_driving(self):
        factory = controller_class(NS(GazeApproach=SimulatedLegacy), NS(Request=NS, Response=NS), fake_approach=True)
        packets = Queue()
        node = factory(NS(image_width=1280, image_height=720), None, packets)
        with patch('ros_trial.chime') as chime:
            for i in range(21):
                now = 100. + i * .25
                packets.put(observation(metadata(now), now))
                node.now = now
                node.control()
        self.assertEqual(node.state, 'arrived')
        self.assertTrue(node.attention.ended)
        self.assertNotIn('forward', node.moves)
        chime.assert_any_call(2)


class SearchLegacy(SimulatedLegacy):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.guard = {'obstacle_stop_enabled': True}
        self.release_at = None
        self.output = (0., 0.)
        self.message = ''

    def sensors_ready(self):
        pass

    def create_publisher(self, kind, topic, depth):
        assert topic == '/cmd_vel'
        return NS(get_subscription_count=lambda: 1,
                  publish=lambda cmd: self.moves.append((cmd.linear.x, cmd.angular.z)))

    def zero(self):
        self.output = (0., 0.)
        if self.publisher is not None:
            self.moves.append((0., 0.))

    def finish(self, state, message):
        self.zero()
        if self.publisher is not None:
            self.release_at = self.now + .5
        super().finish(state, message)

    def control(self):
        if not self.armed and self.publisher is not None:
            self.zero()
            if self.release_at is not None and self.now >= self.release_at:
                self.publisher = self.release_at = None
        else:
            super().control()


def blank(stamp):
    return observation(dict(metadata(stamp), people=[]), stamp)


class SearchTests(unittest.TestCase):
    def test_two_sweeps_pause_and_then_stop(self):
        look = LookAround()
        pulses = []
        continuous = []
        previous = 0.
        for tick in range(420):
            now = 100. + tick * .05
            look.feed(blank(now)[0])
            command = look.command(now) if look.ready(now) else 0.
            if command != previous:
                if command:
                    pulses.append((now, command))
                else:
                    continuous.append(now)
                previous = command
        self.assertEqual([v for _, v in pulses], [-.2, .2, -.2] * 2)
        for stop_at, (resume_at, _) in zip(continuous, pulses[1:]):
            self.assertGreaterEqual(resume_at - stop_at, .99)
        self.assertTrue(look.finished)
        self.assertEqual(previous, 0.)

    def test_repeated_stale_or_malformed_frames_cannot_start_a_turn(self):
        look = LookAround()
        frame = blank(100.)[0]
        for tick in range(21):
            look.feed(frame)
            self.assertFalse(look.ready(100. + tick * .05))
        for now in (101., 101.35, 101.75):
            look.feed(blank(now)[0])
        self.assertTrue(look.ready(101.75))
        self.assertFalse(look.ready(102.60))
        look.feed(observation(dict(metadata(101.8), people=None), 101.8)[0])
        self.assertFalse(look.ready(101.8))

    def make_node(self, *, search_only=False):
        twist = lambda: NS(linear=NS(x=0.), angular=NS(z=0.))
        legacy = NS(GazeApproach=SearchLegacy, base=NS(Twist=twist))
        factory = controller_class(legacy, NS(Request=NS, Response=NS), search_only=search_only)
        node = factory(NS(image_width=1280, image_height=720), None, Queue())
        return node

    def step(self, node, now, packet):
        node.now = now
        if packet is not None:
            node.packets.put(packet)
        node.control()

    def test_person_stops_search_and_two_second_count_waits_until_after_stop(self):
        node = self.make_node()
        with patch('ros_trial.time.monotonic', side_effect=lambda: node.now), patch.object(node, 'search_space'):
            for i in range(25):
                now = 100. + i * .05
                self.step(node, now, blank(now))
            self.assertEqual(node.output, (0., -.2))
            self.step(node, 101.25, observation(metadata(101.25), 101.25))
            self.assertEqual(node.output, (0., 0.))
            self.assertIsNone(node.attention.current)
            for now in (101.5, 101.8):
                self.step(node, now, observation(metadata(now), now))
            self.step(node, 101.85, observation(metadata(101.85), 101.85))
            self.assertIsNone(node.publisher)
            self.assertIsNotNone(node.attention.current)
            self.assertEqual(node.attention.seconds, 0.)
            self.assertFalse(node.motion_active)
            self.assertNotIn('forward', node.moves)

    def test_obstacle_and_camera_loss_stop_search(self):
        for failure in ('lidar', 'camera', 'guard_off'):
            with self.subTest(failure=failure):
                node = self.make_node()
                with patch('ros_trial.time.monotonic', side_effect=lambda: node.now), patch.object(node, 'search_space') as scan:
                    for i in range(25):
                        now = 100. + i * .05
                        self.step(node, now, blank(now))
                    self.assertEqual(node.output, (0., -.2))
                    if failure == 'lidar':
                        scan.side_effect = ValueError('rotation obstructed')
                        self.step(node, 101.25, blank(101.25))
                    elif failure == 'camera':
                        self.step(node, 102.05, None)
                    else:
                        node.guard['obstacle_stop_enabled'] = False
                        self.step(node, 101.25, blank(101.25))
                    self.assertEqual(node.output, (0., 0.))
                    self.assertIsNotNone(node.release_at)

    def test_search_only_exits_on_detection_without_entering_approach(self):
        node = self.make_node(search_only=True)
        with patch('ros_trial.time.monotonic', side_effect=lambda: node.now), patch.object(node, 'search_space'), patch.object(node, 'advance') as advance:
            for tick in range(25):
                now = 100. + tick * .05
                self.step(node, now, blank(now))
            self.assertEqual(node.output, (0., -.2))
            self.step(node, 101.25, observation(metadata(101.25), 101.25))
            self.assertEqual(node.state, 'search_complete')
            self.assertEqual(node.output, (0., 0.))
            self.assertTrue(node.attention.ended)
            advance.assert_not_called()
        self.assertNotIn('forward', node.moves)


class StressTests(unittest.TestCase):
    def test_window_closes_on_time_whatever_the_reply_order(self):
        window = StressWindow(1.8, 66., 3)
        for i in range(4):
            window.open(('cam', 'a'), 100. + i * .1)
        for stamp, score in ((100.2, 90), (100.0, 70), (99.0, 0), (100.1, None), (100.3, 80)):
            window.add(('cam', 'a'), stamp, score)  # late reply from before the window is ignored
        self.assertIsNone(window.close(101.7))
        verdict = window.close(101.81)
        self.assertEqual((verdict['since'], verdict['stamp'], verdict['mean'], verdict['samples'], verdict['high']),
                         (100., 100.3, 80, 3, True))
        self.assertIsNone(window.close(200.))
        window.open(('cam', 'a'), 102.)
        window.open(('cam', 'b'), 103.)  # person change restarts
        window.add(('cam', 'a'), 103.1, 90)
        window.add(('cam', 'b'), 103., 10)
        self.assertIsNone(window.close(104.))
        self.assertIs(window.close(104.81), False)  # too few scores: no verdict

    def test_new_person_uses_fixed_baseline_until_learned(self):
        class Store:
            known = None

            def passive_baseline_dict(self, _pid):
                return self.known

        fixed_baseline(NS(PersonStore=Store))
        store = Store()
        self.assertEqual(store.passive_baseline_dict(1)['brow_mean'], FIXED_BASELINE['brow'][0])
        store.known = {'brow_mean': .5}
        self.assertEqual(store.passive_baseline_dict(1), {'brow_mean': .5})

    def test_overtaken_upload_is_not_processed(self):
        seen = []

        class Handler(BaseHTTPRequestHandler):
            def do_POST(self):
                seen.append(self.rfile.read(int(self.headers['Content-Length'])))
                self.send_response(200)
                self.send_header('Content-Length', '12')
                self.end_headers()
                self.wfile.write(b'{"score": 1}')

            def log_message(self, *_args):
                pass

        keep_alive(Handler)
        keep_order(Handler)
        web = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        Thread(target=web.serve_forever, daemon=True).start()
        server = StressServer(f'http://127.0.0.1:{web.server_port}/')
        try:
            with patch.dict('os.environ', {}, clear=True):
                scores = [upload(server, None, 'run', (None, stamp, str(stamp).encode()))
                          for stamp in (1.0, 3.0, 2.0, 4.0)]
        finally:
            server.connection.close()
            web.shutdown()
            web.server_close()
        self.assertEqual(scores, [1, 1, None, 1])
        self.assertEqual(seen, [b'1.0', b'3.0', b'4.0'])

    def test_clear_text_url_is_refused(self):
        for url in ('https://192.168.1.5:8000/', 'http://127.0.0.1:8800/'):
            self.assertEqual(check_url(url), url)
        for url in ('http://192.168.1.5:8000/', 'ftp://x/', 'auto'):
            with self.assertRaises(ValueError):
                check_url(url)

    def test_connection_is_reused_and_dropped_on_error(self):
        peers = []

        class Handler(BaseHTTPRequestHandler):
            def do_POST(self):
                body = self.rfile.read(int(self.headers['Content-Length']))
                peers.append(self.client_address[1])
                self.send_response(401 if body == b'bad' else 200)
                self.send_header('Content-Length', '2')
                self.end_headers()
                self.wfile.write(b'{}')

            def log_message(self, *_args):
                pass

        keep_alive(Handler)
        web = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        Thread(target=web.serve_forever, daemon=True).start()
        server = StressServer(f'http://127.0.0.1:{web.server_port}/')
        try:
            self.assertEqual([server.post(b'ok', {}), server.post(b'ok', {})], [b'{}'] * 2)
            with self.assertRaises(OSError):
                server.post(b'bad', {})
            self.assertEqual(server.post(b'ok', {}), b'{}')
        finally:
            server.connection.close()
            web.shutdown()
            web.server_close()
        self.assertEqual(len(set(peers[:3])), 1)
        self.assertNotEqual(peers[3], peers[0])

    def test_face_id_gets_more_threads_only_while_loading(self):
        used = []

        def session(_model, sess_options, **_kwargs):
            used.append(sess_options.intra_op_num_threads)

        ort = NS(InferenceSession=session)

        class Features:
            def __init__(self):
                ort.InferenceSession('m', sess_options=NS(intra_op_num_threads=1), providers=[])

        add_face_threads(NS(FaceFeatures=Features), ort)
        Features()
        self.assertEqual(used, [SFACE_THREADS])
        self.assertIs(ort.InferenceSession, session)

    def test_face_crop_is_fixed_size_and_under_limit(self):
        noise = numpy.random.randint(0, 256, (720, 1280, 3), numpy.uint8)
        for box in ((0, 0, 80, 90), (1200, 640, 80, 80), (300, 0, 700, 700)):
            data = face_jpeg(noise, box)
            self.assertLessEqual(len(data), 1_000_000)
            self.assertEqual(cv2.imdecode(numpy.frombuffer(data, numpy.uint8), 1).shape, (720, 720, 3))

    def test_chosen_face_is_followed_until_lost(self):
        def person(pid, x, size=40):
            return dict(person_id=pid, identity_state='confirmed', face_bbox_xywh=[x, 0, size, size])

        calls = []

        class Detector:
            def __init__(self):
                self.identity = NS(select=lambda pid: calls.append('select ' + pid),
                                   release=lambda: calls.append('release'))
                self.full, self.face = [], []

            def detect(self, _frame):
                calls.append('full')
                return self.full

            def detect_selected_face(self, _frame, pid, box):
                calls.append(f'face {pid} {box[0]}')
                return self.face

        add_face_tracking(NS(PersonDetector=Detector))
        node = Detector()
        with patch('camera_entry.time.monotonic', return_value=10.):
            node.full = [person('P01', 1), person('P02', 2, 60)]
            self.assertEqual([p['person_id'] for p in node.detect(None)], ['P02'])  # biggest face is chosen
            node.face = [person('P02', 9)]
            self.assertEqual([p['person_id'] for p in node.detect(None)], ['P02'])  # P01 is no longer reported
            self.assertEqual(calls, ['full', 'select P02', 'face P02 2'])
            calls.clear()
            node.stress_lock = None
            node.full = [person('P01', 5)]
            node.detect(None)
            node.face = [person('P01', 9)]
            node.detect(None)
            self.assertEqual(calls, ['full', 'select P01', 'face P01 5'])
            calls.clear()
            node.face, node.full = [], [person('P02', 2)]
            self.assertEqual([node.detect(None) for _ in range(5)], [[]] * 5)  # never switches person
            self.assertEqual(calls, ['face P01 9', 'face P01 9', 'full', 'face P01 9', 'face P01 9', 'full', 'face P01 9'])
        calls.clear()
        with patch('camera_entry.time.monotonic', return_value=16.):
            self.assertEqual(node.detect(None), node.full)
        self.assertEqual(calls, ['face P01 9', 'full', 'release', 'full', 'select P02'])

    def test_approach_waits_for_high_stress_of_same_person(self):
        class Legacy(SimulatedLegacy):
            def create_subscription(self, *_args):
                pass
        factory = controller_class(NS(GazeApproach=Legacy), NS(Request=NS, Response=NS), stress_type=object)
        node = factory(NS(image_width=1280, image_height=720), None, Queue())
        node.allow_range = True

        def run(first, count):
            for i in range(count):
                node.now = first + i * .25
                node.packets.put(observation(metadata(node.now), node.now))
                node.control()

        def verdict(person, high):
            node.on_stress(NS(data=json.dumps(dict(session='camera', person=person, stamp=node.now, high=high))))

        run(100., 25)
        for person, high in (('P01', False), ('P02', True)):
            verdict(person, high)
            run(node.now + .25, 2)
            self.assertEqual(node.moves, [])
        verdict('P01', True)
        run(node.now + .25, 2)
        self.assertEqual(node.moves, ['forward'])


class BridgeTests(unittest.TestCase):
    def test_short_loss_before_lock_keeps_counting(self):
        def look(stamp):
            return Observation('s', 'P', stamp, 1280, 720, (0, 0, 10, 10))
        gate = Attention()
        stamp = 100.
        for step in range(30):  # looks for 0.2 s, loses the gaze for 1.0 s, repeatedly
            now = stamp = 100. + step * .2
            if step % 6 < 2:
                gate.feed(look(stamp), 'ok', now)
            else:
                gate.feed(None, '顔がこちらを向くのを待っています', now)
            if gate.seconds >= HOLD_SECONDS:
                break
        self.assertGreaterEqual(gate.seconds, HOLD_SECONDS)
        self.assertTrue(gate.ready(now) or gate.seconds >= HOLD_SECONDS)


@patch('ros_trial.NEAR_STOP_ONLY', False)  # the strict mode
class MapEvidenceTests(unittest.TestCase):
    def node_and_calls(self):
        import sys
        from pathlib import Path
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'mirs260x_migration' / 'tools'))
        calls = []
        def fresh_live():  # the real code builds a new LiveScan for every scan
            return NS(allows=lambda linear, angular, known_free=None, post_gap_free=None:
                      calls.append((known_free, post_gap_free)) or (True, 'clear'))

        class Legacy(SimulatedLegacy):
            buffer = NS(lookup_transform=lambda *_a: NS(transform=NS(
                translation=NS(x=0., y=0., z=0.), rotation=NS(x=0., y=0., z=0., w=1.))))

            def verified_scan(self, scan):
                return fresh_live(), 'laser'
        base = NS(rclpy=NS(time=NS(Time=NS(from_msg=lambda stamp: stamp))), TransformException=RuntimeError)
        factory = controller_class(NS(GazeApproach=Legacy, base=base), NS(Request=NS, Response=NS))
        return factory(NS(image_width=1280, image_height=720), None, Queue()), calls

    def test_fresh_map_is_passed_to_allows_and_stale_one_is_not(self):
        import time
        node, calls = self.node_and_calls()
        scan = NS(header=NS(stamp=None))
        node.verified_scan(scan)[0].allows(.1, 0.)
        self.assertEqual(calls[-1], (None, None))          # no map yet: as strict as before
        info = NS(resolution=.05, width=80, height=80, origin=NS(orientation=NS(z=0., w=1.), position=NS(x=-2., y=-2.)))
        node.free_map = (info, numpy.zeros((80, 80), int), time.monotonic())
        node.verified_scan(scan)[0].allows(.1, 0.)
        known_free, post_gap_free = calls[-1]
        self.assertTrue(known_free(.30, -.246) and post_gap_free())   # an all-free map vouches for the shadow
        info_busy = numpy.zeros((80, 80), int)
        info_busy[40, 46] = 100                             # an occupied cell next to the sample
        node.free_map = (info, info_busy, time.monotonic())
        node.verified_scan(scan)[0].allows(.1, 0.)
        self.assertFalse(calls[-1][0](.30, -.246))
        node.free_map = (info, numpy.zeros((80, 80), int), time.monotonic() - 6)
        node.verified_scan(scan)[0].allows(.1, 0.)
        self.assertEqual(calls[-1], (None, None))          # a stale map is ignored


class LeftoverPublisherTests(unittest.TestCase):
    def test_output_left_from_previous_attempt_does_not_block_the_start(self):
        class Legacy(SimulatedLegacy):
            def destroy_publisher(self, publisher):
                self.destroyed = publisher

            def start(self, request, response):  # the real base refuses while an output exists
                if not self.armed or self.state != 'preview' or self.publisher is not None:
                    response.success, response.message = False, '先に安定した距離を確認してください'
                    return response
                return super().start(request, response)
        node = controller_class(NS(GazeApproach=Legacy), NS(Request=NS, Response=NS))(
            NS(image_width=1280, image_height=720), None, Queue())
        left = object()
        node.publisher, node.release_at, node.armed, node.state = left, 100.5, True, 'preview'
        node.attention.locked = ('camera', 'P01')
        node.advance(100.)
        self.assertIs(node.destroyed, left)
        self.assertEqual(node.state, 'approaching')


class NearStopOnlyTests(unittest.TestCase):
    def test_only_the_near_stop_remains(self):
        import sys
        from pathlib import Path
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'mirs260x_migration' / 'tools'))
        from ros_trial import near_stop_only
        from robot_geometry import GEOMETRY
        live = NS(points=[(3., 0.)], geometry=GEOMETRY,
                  allows=lambda *a, **k: (False, 'travel_direction_unobserved'))
        near_stop_only(live)
        self.assertTrue(live.allows(.3, 0., known_free=None, post_gap_free=None)[0])  # unobserved space: ignored
        live.points = [(.30, 0.)]                                                     # a return inside the stop circle
        self.assertFalse(live.allows(.3, 0.)[0])

    def test_camera_lidar_mismatch_does_not_stop(self):
        node = FieldStopTests().node()
        node.attention.current = observation(metadata(100.), 100.)[0]
        node.attention.locked = node.attention.current.identity
        node.target = NS(source='s', person_id='P01')
        node.one_look = NS(x=2., y=1.5, context=lambda *_: None, image_error=lambda _c: 0.)  # 37 deg off the face
        node.turned_at = 90.
        with patch('ros_trial.time.monotonic', side_effect=[10., 20., 30.]):
            for _ in range(3):
                node.person()


class PostShadowTests(unittest.TestCase):
    def test_post_shadow_counts_as_seen_only_for_the_travel_direction(self):
        from ros_trial import post_shadow_counts_as_seen

        class Live:  # the real LiveScan's shape: direction_clear() and the body sweep both ask observed()
            self_model = NS(shadowed=lambda x, y: (x, y) == (.31, -.29))
            def observed(self, x, y, margin=.04):
                return (x, y) not in ((.31, -.29), (.31, .29))
            def direction_clear(self, linear, known_free=None, post_gap_free=None):
                return all(self.observed(x, y, margin=0.) for x, y in self.samples), 'travel_direction_unobserved'

        live = Live()
        post_shadow_counts_as_seen(live)
        live.samples = [(.31, -.29)]                       # hidden by the frame post: now accepted
        self.assertTrue(live.direction_clear(.1)[0])
        live.samples = [(.31, .29)]                        # unseen without a post shadow: still a stop
        self.assertFalse(live.direction_clear(.1)[0])
        self.assertFalse(live.observed(.31, -.29))         # outside direction_clear (body sweep): unchanged


class WaitTests(unittest.TestCase):
    def test_transient_obstacle_wait_is_tolerated_then_aborts(self):
        factory = controller_class(NS(GazeApproach=SimulatedLegacy), NS(Request=NS, Response=NS))
        node = factory(NS(image_width=1280, image_height=720), None, Queue())
        node.allow_range = True

        def run(first, count):
            for i in range(count):
                node.now = first + i * .25
                node.packets.put(observation(metadata(node.now), node.now))
                node.control()
        run(100., 12)
        self.assertTrue(node.motion_active)
        node.state = 'waiting_obstacle'
        run(node.now + .25, 4)    # 1 s stopped and waiting: still on
        self.assertTrue(node.motion_active)
        node.state = 'approaching'
        run(node.now + .25, 2)    # cleared: the timer starts over
        node.state = 'waiting_obstacle'
        run(node.now + .25, 8)    # 2 s
        self.assertTrue(node.motion_active)
        run(node.now + .25, 6)    # beyond WAIT_SECONDS
        self.assertFalse(node.motion_active)


class RestartTests(unittest.TestCase):
    def test_camera_queue_is_drained_while_waiting_to_restart(self):
        factory = controller_class(NS(GazeApproach=SimulatedLegacy), NS(Request=NS, Response=NS))
        node = factory(NS(image_width=1280, image_height=720), None, Queue(maxsize=32))
        node.attention.stop('done')
        for i in range(30):
            node.packets.put(observation(metadata(100. + i * .04), 100. + i * .04))
        node.now = 101.5
        node.control()
        self.assertTrue(node.packets.empty())


class SoundTests(unittest.TestCase):
    def test_low_sound_once_when_recognition_is_lost(self):
        factory = controller_class(NS(GazeApproach=SimulatedLegacy), NS(Request=NS, Response=NS))
        node = factory(NS(image_width=1280, image_height=720), None, Queue())
        with patch('ros_trial.chime') as chime:
            for i in range(3):
                node.now = 100. + i * .25
                node.packets.put(observation(metadata(node.now), node.now))
                node.control()
            for seconds in (101., 104., 110.):
                node.now = seconds
                node.control()
        self.assertEqual([c.kwargs for c in chime.call_args_list], [{}, {'low': True}])


class PortTests(unittest.TestCase):
    def test_busy_camera_port_is_skipped(self):
        import socket
        from run import free_port
        with socket.socket() as busy:
            busy.bind(('127.0.0.1', 0))
            port = busy.getsockname()[1]
            self.assertNotEqual(free_port(port), port)

    def test_time_wait_from_the_last_run_does_not_move_the_port(self):
        import socket
        from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
        from run import free_port
        server = ThreadingHTTPServer(('127.0.0.1', 0), BaseHTTPRequestHandler)
        port = server.server_address[1]
        Thread(target=server.handle_request, daemon=True).start()
        with socket.create_connection(('127.0.0.1', port)) as client:
            client.sendall(b'GET / HTTP/1.0\r\n\r\n')
            while client.recv(4096):                 # read to EOF: the server closed first
                pass
        server.server_close()                       # the server side closed first: its port is in TIME-WAIT
        self.assertEqual(free_port(port), port)


class FieldStopTests(unittest.TestCase):
    """Stops seen in the 2026-12-07 field logs."""
    def node(self):
        factory = controller_class(NS(GazeApproach=SimulatedLegacy), NS(Request=NS, Response=NS))
        config = NS(image_width=1280, image_height=720, camera_x_m=0., camera_y_m=0., camera_yaw_deg=0.,
                    cx_px=640., fx_px=900.)
        return factory(config, None, Queue())

    @patch('ros_trial.NEAR_STOP_ONLY', False)  # the strict mode
    def test_mismatch_is_judged_only_on_images_taken_after_turning(self):
        node = self.node()
        node.attention.current = observation(metadata(100.), 100.)[0]
        node.attention.locked = node.attention.current.identity
        node.target = NS(source='s', person_id='P01')
        node.one_look = NS(x=2., y=.8, context=lambda *_: None, image_error=lambda _c: 0.)  # ~360 px off the face
        node.turned_at = 99.95                       # the image is from the turn: never a stop
        with patch('ros_trial.time.monotonic', side_effect=[10., 13.5, 14.]):  # 3.5 s > MISMATCH_SECONDS (3.0); 21.8 deg > MISMATCH_DEG (15)
            node.person()
            node.person()
            node.turned_at = 90.                     # settled images: a persisting mismatch stops
            with self.assertRaises(ValueError):
                node.person()

    def test_small_angle_gap_at_lidar_range_is_allowed(self):
        node = self.node()
        node.attention.current = observation(metadata(100.), 100.)[0]
        node.attention.locked = node.attention.current.identity
        node.target = NS(source='s', person_id='P01')
        node.one_look = NS(x=2., y=.3, context=lambda *_: None, image_error=lambda _c: 0.)  # 8.5 deg < MISMATCH_DEG
        node.turned_at = 90.
        with patch('ros_trial.time.monotonic', side_effect=[10., 20.]):
            node.person()
            node.person()

    def test_turning_in_place_is_not_counted_as_no_progress(self):
        node = self.node()
        node.motion_active = True
        node.progress_at = 0.
        node.output = (0., .3)
        node.control()
        self.assertGreater(node.progress_at, 0.)

    def test_lidar_track_is_kept_while_the_camera_is_lost(self):
        node = self.node()
        updates = []
        node.armed = True
        node.locked_at = float('inf')                # inside the grace period
        node.attention.locked = ('camera', 'P01')
        node.one_look = NS(failed=False, last_stamp=99.8,
                           update=lambda points, stamp, now, lin, ang: updates.append((stamp, lin, ang)))
        node.scans = [(NS(header=NS(stamp=NS(sec=100, nanosec=0))), float('inf'))]
        node.verified_scan = lambda scan: (NS(points=[]), 'laser')
        node.control()
        self.assertEqual(updates, [(100., 0., 0.)])
        self.assertTrue(node.armed)


class ProductionTests(unittest.TestCase):
    def test_full_flow_starts_server_and_relay_and_stops_them(self):
        import run
        started = []

        def popen(command, **_):
            child = NS(pid=len(started) + 1, wait=lambda timeout=None: 0, command=command)
            relay = len(started) == 1
            child.poll = lambda: 0 if relay and len(started) >= 3 else None  # relay exits after the browser opened
            started.append(child)
            return child
        ports = iter([False, True])  # 8794 free, then server up
        with patch('run.subprocess.run') as make, patch('run.subprocess.Popen', side_effect=popen),                 patch('run.reachable', side_effect=lambda port: next(ports, True)),                 patch('run.os.killpg', create=True) as kill, patch('run.time.sleep'),                 patch('run.wait_pose', return_value={'x': 0., 'y': 0., 'a': 0.}), patch('run.session_state', return_value={}), patch('run.desktop_env', return_value={'DISPLAY': ':0'}), patch('run.kiosk_browser', side_effect=lambda browser, env: popen(['kiosk'])),                 patch('run.shutil.which', return_value='chromium'), patch.dict('run.os.environ', {'DISPLAY': ':0', 'STRESS_TOKEN': 'x' * 24}):
            with self.assertRaises(RuntimeError):
                run.production(NS(root=run.Path('/r'), fake_approach=True,
                                  stress_url='https://jetson:8443/', stress_ca=run.Path('/c/cert.pem')))
        self.assertEqual(make.call_args[0][0][-1], 'up')
        self.assertEqual(started[0].command[-3:], ['--enable-approach', '--unattended', '--fake-approach'])
        self.assertEqual(started[1].command[1:4], ['stress_relay.py', '--jetson', 'https://jetson:8443/'])
        self.assertEqual(started[1].command[4], '--jetson-ca')
        self.assertEqual(started[2].command, ['kiosk'])
        killed = [call[0][0] for call in kill.call_args_list]
        self.assertIn(1, killed)  # the still-running server is stopped
        self.assertIn(3, killed)  # and the kiosk browser closed

    def test_sessions_start_by_themselves_and_return_home_between_them(self):
        import run
        states = iter([{'phase': 'idle'}, {'phase': 'stress', 'id': 'A'}, {'phase': 'finished', 'id': 'A'},
                       {'phase': 'finished', 'id': 'A'}])
        polls = []

        def session():
            polls.append(1)
            return next(states, {})
        child = lambda *a, **k: NS(pid=9, wait=lambda timeout=None: 0, poll=lambda: 0 if len(polls) >= 5 else None)
        with patch('run.subprocess.run'), patch('run.subprocess.Popen', side_effect=child),                 patch('run.reachable', side_effect=[False, False, True]), patch('run.os.killpg', create=True),                 patch('run.time.sleep'), patch('run.wait_pose', return_value={'x': 0., 'y': 0., 'a': 0.}),                 patch('run.session_state', side_effect=session), patch('run.desktop_env', return_value=None),                 patch('run.start_session') as start, patch('run.go_home') as home,                 patch.dict('run.os.environ', {'STRESS_TOKEN': 'x' * 24}):
            with self.assertRaises(RuntimeError):
                run.production(NS(root=run.Path('/r'), fake_approach=False, stress_url=None, stress_ca=None))
        self.assertEqual(start.call_count, 2)  # at startup, then after the return home
        home.assert_called_once()


class FakeNav:
    """The navigation gateway: preview/start/heartbeat, finishing a run on the next status poll."""
    def __init__(self, pose, turn_gain=1.):
        self.pose, self.turn_gain, self.runs, self.pending = dict(pose), turn_gain, [], None

    def __call__(self, op, body=None):
        if op == 'status':
            if self.pending:
                body, self.pending = self.pending, None
                if 'rotation_deg' in body:
                    self.pose['a'] += math.radians(body['rotation_deg']) * self.turn_gain
                    return dict(active=False, state='rotation_complete', pose=dict(self.pose))
                self.pose.update(x=body['x'], y=body['y'])
                return dict(active=False, state='arrived', pose=dict(self.pose))
            return dict(active=False, state='idle', pose=dict(self.pose))
        if op == 'preview':
            self.plan = body
            return dict(ok=True, plan_id='p')
        if op == 'start':
            self.runs.append(self.plan)
            self.pending = self.plan
            return dict(ok=True, run_id='r', lease='l')
        raise AssertionError(op)


class HomeTests(unittest.TestCase):
    def go(self, nav, home):
        import home as module
        with patch.object(module, 'call', nav), patch.object(module.time, 'sleep'):
            module.go_home(home)

    def test_drives_back_then_turns_to_start_heading(self):
        nav = FakeNav({'x': 1., 'y': 2., 'a': math.radians(170)}, turn_gain=.8)  # turns fall short
        self.go(nav, {'x': 0., 'y': 0., 'a': math.radians(-170)})
        self.assertEqual(nav.runs[0], {'x': 0., 'y': 0.})
        self.assertGreater(nav.runs[1]['rotation_deg'], 0)  # 170 -> -170 is +20 deg (left), not -340
        self.assertLessEqual(abs(math.remainder(nav.pose['a'] - math.radians(-170), math.tau)), math.radians(10))

    def test_already_home_does_nothing(self):
        nav = FakeNav({'x': .1, 'y': 0., 'a': .05})
        self.go(nav, {'x': 0., 'y': 0., 'a': 0.})
        self.assertEqual(nav.runs, [])

    def test_failed_run_is_reported(self):
        import home as module
        nav = FakeNav({'x': 3., 'y': 0., 'a': 0.})
        nav.pending = None
        original = nav.__call__
        def failing(op, body=None):
            reply = original(op, body)
            if op == 'status' and reply['state'] == 'arrived':
                reply.update(state='error', message='blocked')
            return reply
        with patch.object(module, 'call', failing), patch.object(module.time, 'sleep'):
            with self.assertRaises(RuntimeError):
                module.go_home({'x': 0., 'y': 0., 'a': 0.})


if __name__ == '__main__':
    unittest.main()
