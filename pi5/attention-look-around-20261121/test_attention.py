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


def metadata(stamp, person='P01', session='camera'):
    return dict(fresh=True, detection_fresh=True, session_id=session, detection_stamp=stamp,
                people=[dict(person_id=person, identity_state='confirmed',
                             head_yaw_deg=15, head_pitch_deg=10, source_width=1280, source_height=720,
                             face_bbox_xywh=[600, 160, 80, 90])])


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


class QuietDesktopTests(unittest.TestCase):
    def test_desktop_ui_is_switched_off_during_the_flow_and_restored_after(self):
        import run
        values = {('org.gnome.desktop.notifications', 'show-banners'): 'true',
                  ('org.gnome.mutter', 'overlay-key'): "'Super_L'",
                  ('org.gnome.desktop.session', 'idle-delay'): 'uint32 0'}  # already as wanted: left alone

        def fake(_env, action, schema, key, value=None):
            if (schema, key) not in values:
                return None                                   # key missing on this desktop: skipped
            if action == 'set':
                values[schema, key] = value
            return values[schema, key] if action == 'get' else ''

        with patch('run.gsettings', side_effect=fake) as calls:
            with self.assertRaises(KeyboardInterrupt), run.quiet_desktop({}):
                self.assertEqual(values[('org.gnome.desktop.notifications', 'show-banners')], 'false')
                self.assertEqual(values[('org.gnome.mutter', 'overlay-key')], "''")
                raise KeyboardInterrupt                       # Ctrl+C still restores
        self.assertEqual(values, {('org.gnome.desktop.notifications', 'show-banners'): 'true',
                                  ('org.gnome.mutter', 'overlay-key'): "'Super_L'",
                                  ('org.gnome.desktop.session', 'idle-delay'): 'uint32 0'})
        self.assertNotIn(('set', 'org.gnome.desktop.session', 'idle-delay'), [c.args[1:4] for c in calls.call_args_list])


class StressTargetTests(unittest.TestCase):
    def test_measured_face_is_preferred_among_several_people(self):
        node = make_node(stress_type=object)
        node.on_stress(NS(data=json.dumps(dict(session='camera', person='B', stamp=100., high=False))))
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
    """The base controller as the HD trial uses it: one LiDAR range, an output publisher, finish and the unarmed control."""
    def __init__(self, config, settings, enable_motion, obstacle_stop):
        assert enable_motion and not obstacle_stop
        self.config = config
        self.settings = settings or NS(stop_distance_m=1., reference_distance_m=1.5, linear_mps=.1, angular_rps=.4)
        self.now = 100.
        self.state = 'idle'
        self.message = ''
        self.armed = False
        self.motion_active = False
        self.publisher = None
        self.release_at = None
        self.lidar_range = None
        self.output = (0., 0.)
        self.range = None  # (distance, bearing) the LiDAR measures with the image; None = no paired scan yet
        self.moves = []
        self.destroyed = []
        self.scans = []  # (points in base_link, received); empty = no LiDAR scan

    def verified_scan(self, scan):
        return NS(points=scan), None

    def clock(self):
        return self.now

    def distance(self, predicted):
        assert self.body_box == self.target.body_box
        if self.range is None:
            raise ValueError('画像と同時刻のLiDARデータを待っています')
        self.range_details = {'bearing_rad': self.range[1]}
        return self.range[0]

    def create_publisher(self, kind, topic, depth):
        assert topic == '/cmd_vel'
        return NS(publish=lambda cmd: self.moves.append((cmd.linear.x, cmd.angular.z)))

    def destroy_publisher(self, publisher):
        self.destroyed.append(publisher)

    def create_subscription(self, *_args):
        pass

    def count_subscribers(self, topic):
        return 1

    def zero(self):
        self.output = (0., 0.)
        if self.publisher is not None:
            self.moves.append((0., 0.))

    def finish(self, state, message):
        self.zero()
        self.armed = self.motion_active = False
        self.state = state
        self.message = message
        if self.publisher is not None:
            self.release_at = self.now + .5

    def control(self):
        if self.publisher is not None:
            self.zero()
            if self.release_at is not None and self.now >= self.release_at:
                self.publisher = self.release_at = None


def twist():
    return NS(linear=NS(x=0.), angular=NS(z=0.))


def make_node(**options):
    factory = controller_class(NS(GazeApproach=SimulatedLegacy, base=NS(Twist=twist)), NS(Request=NS, Response=NS),
                               **options)
    return factory(NS(image_width=1280, image_height=720), None, Queue())


class DriveTests(unittest.TestCase):
    def test_gaze_then_one_range_then_drive_to_the_point_without_the_camera(self):
        node = make_node()
        with patch('ros_trial.time.monotonic', side_effect=lambda: node.now), patch('ros_trial.chime'):
            for i in range(21):                              # 2 s of gaze, but no LiDAR scan paired yet
                node.now = 100. + i * .25
                node.packets.put(observation(metadata(node.now), node.now))
                node.control()
            self.assertFalse(node.armed)
            self.assertIn('距離確認待ち', node.attention.reason)
            node.range = (2., .3)                            # 2 m, 17 deg to the left
            node.now += .25
            node.packets.put(observation(metadata(node.now), node.now))
            node.control()
            self.assertTrue(node.armed)
            self.assertEqual(node.attention.locked, ('camera', 'P01'))
            for _ in range(400):                             # the camera is gone: driving goes on by dead reckoning
                node.now += .05
                node.control()
                if not node.armed:
                    break
            self.assertEqual(node.state, 'arrived')
            moving = [m for m in node.moves if m != (0., 0.)]
            self.assertEqual((moving[0], moving[-1]), ((0., .4), (.1, 0.)))   # turn to face it, then straight
            self.assertAlmostEqual(.1 * moving.count((.1, 0.)) * .05, .7, delta=.06)  # 2 m to the 1 m stop, minus the last 0.3 m
            node.now += 1.
            node.control()
            self.assertTrue(trial_over(node))

    def test_output_left_from_the_previous_attempt_is_reused_without_waiting(self):
        node = make_node()
        left = object()
        node.publisher, node.release_at, node.range = left, 100.5, (2., 0.)
        with patch('ros_trial.time.monotonic', return_value=100.):
            node.begin(observation(metadata(100.), 100.)[0])
        self.assertEqual(node.destroyed, [])
        self.assertIs(node.publisher, left)
        self.assertIsNone(node.release_at)
        self.assertEqual(node.drive_after, 100.)
        self.assertTrue(node.armed and node.state == 'approaching')

    def test_new_sender_sends_only_zero_for_the_first_300ms(self):
        node = make_node()
        node.range = (3., 0.)
        with patch('ros_trial.time.monotonic', side_effect=lambda: node.now):
            node.begin(observation(metadata(100.), 100.)[0])
            for _ in range(5):                                # 100.05 .. 100.25: before the guard has seen it
                node.now += .05
                node.control()
            self.assertEqual(set(node.moves), {(0., 0.)})
            self.assertAlmostEqual(math.hypot(*node.goal), 3.)  # no dead reckoning while waiting
            node.now += .1
            node.control()
        self.assertEqual(node.moves[-1], (.1, 0.))

    def test_last_command_is_repeated_only_while_the_loop_is_late(self):
        node = make_node()
        node.range = (3., 0.)
        with patch('ros_trial.time.monotonic', side_effect=lambda: node.now):
            node.begin(observation(metadata(100.), 100.)[0])
            node.now += .35
            node.control()                                    # drives: (.1, 0) sent at 100.35
        sent = len(node.moves)
        self.assertFalse(node.repeat_output(100.40))          # on time: nothing extra
        self.assertTrue(node.repeat_output(100.50))           # 0.15 s late: same command again
        self.assertEqual(node.moves[sent:], [(.1, 0.)])
        self.assertFalse(node.repeat_output(101.40))          # over 1 s: left to the guard to stop
        node.destroy_publisher(node.publisher)
        self.assertFalse(node.repeat_output(100.50))          # closed sender: never

    def drive_with_scans(self, *scans, goal=3.):
        """Drive toward a point 3 m ahead (dead reckoning alone would go 2 m more), one control step per scan
        ((points, age)); front = within 30 deg, stop at 1 m ahead and at 0.5 m elsewhere."""
        node = make_node(front_half_angle=math.radians(30), side_stop_m=.5)
        node.range = (goal, 0.)
        with patch('ros_trial.time.monotonic', side_effect=lambda: node.now):
            node.begin(observation(metadata(100.), 100.)[0])
            node.now += ros_trial.NEW_SENDER_WAIT              # past the new sender's wait
            for points, age in scans:
                node.scans.append((points, node.now - age))
                node.now += .05
                node.control()
                if not node.armed:
                    break
        return node

    def test_lidar_point_ahead_within_the_stop_distance_ends_as_arrived(self):
        node = self.drive_with_scans(([(1.5, 0.), (0., -.6)], 0.),   # 0.6 m at the side: beyond 0.5 m, drive on
                                     ([(.5, 0.)], 1.),               # a stale scan is not used
                                     ([(.9, .3)], 0.))               # 0.95 m at 18 deg: ahead
        self.assertEqual(node.state, 'arrived')
        self.assertIn('0.95m', node.message)
        self.assertEqual(node.moves[-1], (0., 0.))
        self.assertIn((.1, 0.), node.moves)

    def test_point_elsewhere_stops_only_at_the_shorter_distance_without_arriving(self):
        node = self.drive_with_scans(([(-.7, .2)], 0.),              # 0.73 m behind: inside 1 m, outside 0.5 m
                                     ([(.3, .3)], 0.))               # 0.42 m at 45 deg: not ahead
        self.assertEqual(node.state, 'blocked')
        self.assertIn('アンケートなし', node.message)
        self.assertEqual([m for m in node.moves if m != (0., 0.)], [(.1, 0.)])

    def test_stopped_within_60cm_short_of_the_goal_counts_as_arrived(self):
        near = self.drive_with_scans(([(.3, .3)], 0.), goal=1.5)     # 0.5 m still to go to the 1 m stop
        self.assertEqual(near.state, 'arrived')
        far = self.drive_with_scans(([(.3, .3)], 0.), goal=1.7)      # 0.7 m to go: still blocked
        self.assertEqual(far.state, 'blocked')

    def test_goal_within_30cm_is_not_driven_to(self):
        node = self.drive_with_scans(([(5., 5.)], 0.), goal=1.25)     # 0.25 m to the 1 m stop
        self.assertEqual(node.state, 'arrived')
        self.assertNotIn((.1, 0.), node.moves)

    def test_fake_approach_arrives_without_ranging_or_driving(self):
        node = make_node(fake_approach=True)
        with patch('ros_trial.chime') as chime:
            for i in range(21):
                node.now = 100. + i * .25
                node.packets.put(observation(metadata(node.now), node.now))
                node.control()
        self.assertEqual(node.state, 'arrived')
        self.assertTrue(node.attention.ended)
        self.assertEqual(node.moves, [])
        chime.assert_any_call(2)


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


    def step(self, node, now, packet):
        node.now = now
        if packet is not None:
            node.packets.put(packet)
        node.control()

    def test_person_stops_search_and_two_second_count_waits_until_after_stop(self):
        node = make_node()
        with patch('ros_trial.time.monotonic', side_effect=lambda: node.now):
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
            self.assertNotIn((.1, 0.), node.moves)

    def test_camera_loss_stops_search(self):
        node = make_node()
        with patch('ros_trial.time.monotonic', side_effect=lambda: node.now):
            for i in range(25):
                now = 100. + i * .05
                self.step(node, now, blank(now))
            self.assertEqual(node.output, (0., -.2))
            self.step(node, 102.05, None)
            self.assertEqual(node.output, (0., 0.))
            self.assertIsNotNone(node.release_at)

    def test_search_only_exits_on_detection_without_entering_approach(self):
        node = make_node(search_only=True)
        with patch('ros_trial.time.monotonic', side_effect=lambda: node.now), patch.object(node, 'advance') as advance:
            for tick in range(25):
                now = 100. + tick * .05
                self.step(node, now, blank(now))
            self.assertEqual(node.output, (0., -.2))
            self.step(node, 101.25, observation(metadata(101.25), 101.25))
            self.assertEqual(node.state, 'search_complete')
            self.assertEqual(node.output, (0., 0.))
            self.assertTrue(node.attention.ended)
            advance.assert_not_called()
        self.assertNotIn((.1, 0.), node.moves)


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
        self.assertIn(['make', '-C', str(run.Path('/r')), 'up'], [call[0][0] for call in make.call_args_list])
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


class GuardReleaseTests(unittest.TestCase):
    """Each run.py start calls /front_stop/reset once, so a latched body guard does not keep the wheels at zero."""
    def fake_rclpy(self, service=True, success=True):
        calls = []
        class Future:
            def done(self): return True
            def result(self): return NS(success=success, message='Need fresh clear scan and no active motion command')
        class Client:
            def wait_for_service(self, timeout_sec): return service
            def call_async(self, request): calls.append(request); return Future()
        class Node:
            def create_client(self, kind, name): calls.append(name); return Client()
            def destroy_node(self): calls.append('destroyed')
        rclpy = NS(create_node=lambda name: Node(), spin_until_future_complete=lambda node, future, timeout_sec: None)
        return rclpy, calls

    def test_reset_is_called_and_the_node_closed(self):
        rclpy, calls = self.fake_rclpy()
        self.assertTrue(ros_trial.release_guard(rclpy, NS(Request=lambda: 'request')))
        self.assertEqual(calls, ['/front_stop/reset', 'request', 'destroyed'])

    def test_missing_service_or_refusal_does_not_stop_the_attempt(self):
        for options in ({'service': False}, {'success': False}):
            rclpy, calls = self.fake_rclpy(**options)
            self.assertFalse(ros_trial.release_guard(rclpy, NS(Request=lambda: 'request'), wait=0))
            self.assertEqual(calls[-1], 'destroyed')


if __name__ == '__main__':
    unittest.main()
