"""Exercise the local coordinator and stress relay without hardware."""
import json
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import MagicMock, patch

from server import Handler, InvalidEvent, ROOT, SessionStore, load_record_answers, run_robot_flow
import stress_relay as relay


class FlowTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.start()

    def start(self, *, record_answers=False):
        self.state = SessionStore(self.root, 'bench', True, True, record_answers=record_answers)
        self.session_id = self.state.apply('start', {})['id']

    def event(self, action, **data):
        return self.state.apply(action, {'id': self.session_id, **data})

    def saved(self):
        return json.loads((self.root / f'{self.session_id}.json').read_text(encoding='utf-8'))

    def test_completed_stress_waits_for_approach_before_accepting_answers(self):
        self.state.approach_enabled = True
        self.event('consent', allow=True)
        self.assertEqual(self.event('stress-result', status='completed', index=20, samples=8)['phase'],
                         'approach')
        with self.assertRaises(InvalidEvent):
            self.event('survey', answers=[1] * 6)
        self.assertEqual(self.event('cancel')['phase'], 'approach_stopping')
        with self.assertRaises(InvalidEvent):
            self.state.apply('start', {})

    def test_jetson_failure_still_allows_all_answers_and_game_decline(self):
        self.assertEqual(self.state.view()['phase'], 'consent')
        self.event('consent', allow=True)
        self.event('stress-result', status='unavailable')
        answers = [1, 2, 3, 4, 1, 2]
        self.assertEqual(self.event('survey', answers=answers)['phase'], 'offer')
        self.assertEqual(self.event('game-choice', play=False)['phase'], 'finished')
        self.assertNotIn('survey', self.saved())
        self.assertTrue(self.saved()['survey_completed'])
        self.assertEqual(self.saved()['stress']['status'], 'unavailable')

    def test_new_game_discovery_selection_update_and_removal(self):
        games = self.root / 'games'
        games.mkdir()
        web = self.root / 'web'
        web.mkdir()
        for name in ('game-menu.html', 'game-exit.js'):
            (web / name).write_bytes((ROOT / 'web' / name).read_bytes())
        with patch('server.ROOT', self.root), ThreadingHTTPServer(('127.0.0.1', 0), Handler) as http:
            http.state = self.state
            worker = threading.Thread(target=http.serve_forever)
            worker.start()
            try:
                def get(path):
                    conn = HTTPConnection('127.0.0.1', http.server_port, timeout=5)
                    try:
                        conn.request('GET', path)
                        response = conn.getresponse()
                        return response.status, response.read()
                    finally:
                        conn.close()

                file = games / 'maze.html'
                self.assertEqual(get('/games/maze')[0], 404)
                file.write_bytes(b'<body>first</body>')
                self.assertIn(b'data-game="maze"', get('/game')[1])
                self.event('consent', allow=False)
                self.event('survey', answers=[1] * 6)
                with self.assertRaises(InvalidEvent):
                    self.event('game-choice', play=True, game='missing')
                self.assertEqual(self.event('game-choice', play=True, game='maze')['phase'], 'game')
                status, body = get('/games/maze')
                self.assertEqual(status, 200)
                self.assertIn(b'first', body)
                self.assertIn(b'/api/game-end', body)
                file.write_bytes(b'<body>second</body>')
                self.assertIn(b'second', get('/games/maze')[1])
                file.unlink()
                self.assertEqual(get('/games/maze')[0], 404)
                self.assertNotIn(b'data-game="maze"', get('/game')[1])
            finally:
                http.shutdown()
                worker.join()

    def test_late_result_does_not_replace_cancellation(self):
        self.event('consent', allow=True)
        self.event('skip')
        with self.assertRaises(InvalidEvent):
            self.event('stress-result', status='completed', index=30, samples=8)
        self.assertEqual(self.saved()['stress']['status'], 'cancelled')

    def test_survey_score_is_shown_with_camera_value(self):
        self.event('consent', allow=True)
        self.event('stress-result', status='completed', index=42, samples=8)
        view = self.event('survey', answers=[4, 1, 1, 4, 4, 1])  # calm/relaxed/content high, rest low: least anxious
        self.assertEqual((view['survey_score'], view['stress_index']), (20.0, 42))

    def test_standalone_can_switch_games_without_resubmitting(self):
        session = SessionStore(self.root, 'bench', True, False, no_ui_timeout=True)
        uid = session.apply('start', {})['id']
        session.apply('survey', {'id': uid, 'answers': [2] * 6})
        for game in ('Morio', 'mochi', 'Mine', 'Reversi', 'Tetrinu', 'Ping'):
            play = session.apply('game-choice', {'id': uid, 'game': game, 'play': True})
            self.assertEqual(play['phase'], 'game')
            menu = session.apply('game-return', {'id': uid})
            self.assertEqual(menu['phase'], 'offer')
            self.assertTrue(menu['survey_completed'])
            self.assertIsNone(menu['deadline'])
        self.assertEqual(session.apply('game-choice', {'id': uid, 'play': False})['phase'], 'finished')

    def test_duplicate_submit_and_accepted_game(self):
        self.event('consent', allow=False)
        answers = [4] * 6
        with self.assertRaises(InvalidEvent):
            self.event('survey', answers=[0] + answers[1:])
        self.event('survey', answers=answers)
        self.event('survey', answers=answers)
        self.event('game-choice', play=True, game='Reversi')
        self.event('game-end')
        self.assertNotIn('survey', self.saved())
        self.assertEqual([e['event'] for e in self.saved()['events']].count('survey_completed'), 1)

    def test_unattended_measures_at_once_and_ends_quietly_without_a_person(self):
        self.state = SessionStore(self.root, 'bench', True, True, unattended=True, approach_enabled=True)
        self.session_id = self.state.apply('start', {})['id']
        self.assertEqual(self.state.view()['phase'], 'stress')
        self.assertEqual(self.event('stress-result', status='unavailable')['phase'], 'finished')
        self.session_id = self.state.apply('start', {})['id']
        self.assertEqual(self.event('stress-result', status='completed', index=50, samples=8)['phase'], 'approach')
        self.state = SessionStore(self.root, 'bench', True, True, unattended=True, approach_enabled=True)
        self.session_id = self.state.apply('start', {})['id']
        self.assertEqual(self.event('stress-result', status='gazed')['phase'], 'approach')  # no value needed

    @patch('server.Path.is_file', return_value=False)  # local camera mode without remote_sensing.flag
    def test_camera_stays_on_between_sessions_and_closes_only_for_approach(self, _is_file):
        self.state = SessionStore(self.root, 'bench', True, True, unattended=True, approach_enabled=True)
        started, killed = [], []

        def popen(command, **_):
            child = MagicMock(pid=len(started) + 1, returncode=None)
            child.poll.return_value = None  # the camera keeps running; approach never finishes here
            child.__enter__.return_value = child
            started.append(command[-1])
            return child
        stopping = threading.Event()
        with patch('server.subprocess.Popen', side_effect=popen),                 patch('server.os.killpg', create=True, side_effect=lambda pid, sig: killed.append(pid)):
            worker = threading.Thread(target=run_robot_flow, args=(self.state, stopping))
            worker.start()
            for _ in range(2):  # two sessions without a person
                self.session_id = self.state.apply('start', {})['id']
                time.sleep(.5)
                self.event('stress-result', status='unavailable')
                time.sleep(.5)
            self.assertEqual([name.endswith('preview.py') for name in started], [True])
            self.session_id = self.state.apply('start', {})['id']
            self.event('stress-result', status='completed', index=50, samples=8)
            time.sleep(.6)
            stopping.set()
            worker.join(5)
        self.assertEqual(killed[0], 1)  # the camera is closed before the approach starts
        self.assertTrue(started[1].endswith('run.py'))  # then the approach trial

    def test_fake_approach_arrival_opens_survey(self):
        self.state = SessionStore(self.root, 'bench', True, True, approach_enabled=True)
        self.session_id = self.state.apply('start', {})['id']
        self.event('consent', allow=True)
        self.event('stress-result', status='completed', index=70, samples=8)
        self.assertEqual(self.state.view()['phase'], 'approach')
        child = MagicMock(returncode=0, pid=1)
        child.poll.return_value = 0
        child.__enter__.return_value = child
        stopping = threading.Event()

        def popen(command, **_):
            stopping.set()  # one pass is enough
            self.command = command
            return child
        with patch('server.subprocess.Popen', side_effect=popen), patch.object(stopping, 'is_set', return_value=False):
            run_robot_flow(self.state, stopping, fake_approach=True)
        self.assertEqual(self.command[-1], '--fake-approach')
        self.assertEqual(self.state.view()['phase'], 'survey')
        self.assertEqual(self.saved()['approach'], 'arrived')

    def test_enabled_saves_all_answers_and_rejects_changed_duplicate(self):
        self.start(record_answers=True)
        self.event('consent', allow=False)
        answers = [1, 2, 3, 4, 1, 2]
        view = self.event('survey', answers=answers)
        self.assertTrue(view['survey_completed'])
        self.assertTrue(view['survey_saved'])
        self.assertEqual(self.saved()['survey']['answers'], answers)
        self.assertEqual(self.saved()['survey']['score'], 53.3)
        with self.assertRaises(InvalidEvent):
            self.event('survey', answers=[3] * 6)

    def test_setting_defaults_off_and_requires_json_boolean(self):
        path = self.root / 'settings.json'
        self.assertFalse(load_record_answers(path))
        for enabled in (False, True):
            path.write_text(json.dumps({'record_answers': enabled}), encoding='utf-8')
            self.assertIs(load_record_answers(path), enabled)
        path.write_text('{"record_answers":"false"}', encoding='utf-8')
        with self.assertRaises(ValueError):
            load_record_answers(path)

    def test_deadline_returns_to_self_check(self):
        self.event('consent', allow=True)
        with patch('server.time.time', return_value=self.state.current['deadline'] + 1):
            self.state.expire()
        self.assertEqual(self.saved()['phase'], 'survey')
        self.assertEqual(self.saved()['stress']['status'], 'timeout')

    def test_without_stress_starts_at_survey_without_an_audio_step(self):
        self.state = SessionStore(self.root, 'bench', False, False)
        view = self.state.apply('start', {})
        self.session_id = view['id']
        self.assertEqual(view['phase'], 'survey')
        self.assertNotIn('voice', self.saved())
        self.assertEqual(self.event('survey', answers=[2] * 6)['phase'], 'finished')


class RelayTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.frames = Path(folder.name)
        patcher = patch('stress_relay.FRAME_LOG', self.frames)
        patcher.start()
        self.addCleanup(patcher.stop)
    def test_only_the_tracked_head_is_sent(self):
        image = b'\xff\xd8demo\xff\xd9'
        row = {'fresh': True, 'capture_stamp': 100, 'session_id': 'stream', 'head_box': [10, 20, 110, 120]}
        with patch('stress_relay.read', return_value=image) as read, patch('stress_relay.query', return_value=row):
            self.assertEqual(relay.fresh_frame('http://127.0.0.1:8772', 0), (100, 'stream', image, [10, 20, 110, 120], False))
            self.assertEqual(read.call_args.args[0], 'http://127.0.0.1:8772/head.jpg')
            self.assertIsNone(relay.fresh_frame('http://127.0.0.1:8772', 100))
        with patch('stress_relay.read') as read, patch('stress_relay.query', return_value=dict(row, head_box=None)):
            self.assertEqual(relay.fresh_frame('http://127.0.0.1:8772', 0), (100, 'stream', None, None, False))
            read.assert_not_called()

    def test_no_face_is_reported_and_ends_unavailable(self):
        clock = iter(range(100, 10_000))
        now = iter(x / 2 for x in range(200, 10_000))  # 0.5 s per call: the deadline is reached
        frames = iter((stamp, 'cam', b'jpg', [0, 0, 9, 9], False) for stamp in range(1, 1000))

        def query(url, **_):
            if url.endswith('/api/worker'):
                return {'phase': 'stress', 'id': 'S'}
            return {'timestamp': float(_['headers']['X-Timestamp']), 'score': None}
        args = type('Args', (), {'coordinator': 'http://127.0.0.1:8794', 'camera': 'c', 'require_score': False, 'jetson': 'https://j:8443'})
        with patch('stress_relay.query', side_effect=query), patch('stress_relay.fresh_frame', side_effect=lambda *a: next(frames)), \
                patch('stress_relay.time.time', side_effect=lambda: next(now)), \
                patch('stress_relay.time.monotonic', side_effect=lambda: next(clock)), \
                patch('stress_relay.time.sleep'), patch('stress_relay.log') as log:
            result = relay.measure(args, 'w', 'j', 'S', 120)
        self.assertEqual(result['status'], 'unavailable')
        self.assertTrue(any('顔なし' in call.args[0] for call in log.call_args_list))
        rows = [json.loads(line) for line in (self.frames / 'stress-frames-S.jsonl').read_text().splitlines()]
        self.assertEqual(rows[0]['capture'], 1)
        self.assertEqual(rows[0]['status'], 'no_face')
        self.assertLessEqual(rows[0]['sent'], rows[0]['replied'])

    def test_face_change_restarts_count_instead_of_error(self):
        clock = iter(range(100, 10_000))
        frames = iter((stamp, 'cam', b'jpg', [0, 0, 9, 9], False) for stamp in range(1, 100))

        def query(url, **_):
            if url.endswith('/api/worker'):
                return {'phase': 'stress', 'id': 'S'}
            stamp = float(_['headers']['X-Timestamp'])
            return {'timestamp': stamp, 'score': 40. if stamp < 5 else 70., 'face_id': 1 if stamp < 5 else 2}
        args = type('Args', (), {'coordinator': 'http://127.0.0.1:8794', 'camera': 'c', 'require_score': False, 'jetson': 'https://j:8443'})
        with patch('stress_relay.query', side_effect=query), patch('stress_relay.fresh_frame', side_effect=lambda *a: next(frames)), \
                patch('stress_relay.time.time', return_value=100), patch('stress_relay.time.monotonic', side_effect=lambda: next(clock)), \
                patch('stress_relay.time.sleep'):
            result = relay.measure(args, 'w', 'j', 'S', 1000)
        self.assertEqual(result['status'], 'completed')
        self.assertEqual(result['index'], 70.)  # only the second person's values

    def run_frames(self, frames, scores, require_score=False):
        """measure() over frames (stamp, facing); scores maps a stamp to the Jetson's (score, face_id)."""
        clock = iter(range(100, 10_000))
        frames = iter((stamp, 'cam', b'jpg', [0, 0, 9, 9], facing) for stamp, facing in frames)

        def query(url, **_):
            if url.endswith('/api/worker'):
                return {'phase': 'stress', 'id': 'S'}
            stamp = float(_['headers']['X-Timestamp'])
            score, person = scores(stamp)
            return {'timestamp': stamp, 'score': score, 'face_id': person}
        args = type('Args', (), {'coordinator': 'http://127.0.0.1:8794', 'camera': 'c', 'require_score': require_score, 'jetson': 'https://j:8443'})
        with patch('stress_relay.query', side_effect=query), patch('stress_relay.fresh_frame', side_effect=lambda *a: next(frames)),                 patch('stress_relay.time.time', return_value=100), patch('stress_relay.time.monotonic', side_effect=lambda: next(clock)),                 patch('stress_relay.time.sleep'):
            return relay.measure(args, 'w', 'j', 'S', 1000)

    def test_face_loss_keeps_values_of_the_same_id(self):
        result = self.run_frames(((s, False) for s in range(1, 100)),
                                 lambda s: (None, None) if s % 2 == 0 else (40. if s < 5 else 60., 1))
        self.assertEqual(result['status'], 'completed')
        self.assertLess(result['index'], 60.)  # the values before the face losses still count

    def watch(self, statuses):
        """The seconds GazeWatch has added up after polling the given (stamp, facing) statuses."""
        watch = relay.GazeWatch('c')
        waits = iter([False] * len(statuses) + [True])
        watch.stopped = type('E', (), {'wait': lambda self, _: next(waits)})()
        rows = iter(dict(fresh=True, capture_stamp=stamp, facing_robot=facing) for stamp, facing in statuses)
        with patch('stress_relay.query', side_effect=lambda *a, **k: next(rows)):
            watch.run()
        return watch.seconds

    def test_gaze_seconds_add_up_in_their_own_thread(self):
        self.assertEqual(self.watch([(1, False), (2, True), (2.5, True), (3.5, True), (4, True)]), 2.0)
        self.assertEqual(self.watch([(1, True), (4, True), (5, True), (6, True)]), 2.0)  # a 3 s gap starts again at 4
        self.assertEqual(self.watch([(1, True), (1, True), (1.5, True)]), .5)  # a repeated stamp counts once

    def test_standalone_waits_for_score_despite_gaze(self):
        with patch('stress_relay.GazeWatch') as watch:
            watch.return_value.seconds = 3
            result = self.run_frames(((i, True) for i in range(1, 100)),
                                     lambda i: (None, None) if i < 4 else (63., 1),
                                     require_score=True)
        self.assertEqual(result['status'], 'completed')
        self.assertEqual(result['index'], 63.)

    def test_two_seconds_facing_ends_with_the_values_so_far(self):
        for scores, expected in ((lambda s: (30., 1), {'status': 'completed', 'index': 30., 'samples': 3}),
                                 (lambda s: (None, None), {'status': 'gazed'})):
            seconds = iter([0, 0, 0, 0, 0, 0, 2.0, 2.0, 2.0, 2.0])
            fake = type('Gaze', (), {'seconds': property(lambda self: next(seconds, 2.0)),
                                     'start': lambda self: None, 'stopped': type('E', (), {'set': lambda self: None})()})
            with patch('stress_relay.GazeWatch', return_value=fake()):
                self.assertEqual(self.run_frames([(s, False) for s in range(1, 100)], scores), expected)

    def test_measurement_closes_on_session_change(self):
        with patch('stress_relay.time.time', return_value=100), patch('stress_relay.query', return_value={'phase': 'survey'}):
            args = type('Args', (), {'coordinator': 'http://127.0.0.1:8794', 'camera': 'c'})
            self.assertIsNone(relay.measure(args, 'mock', 'mock', 'session', 110))

    def test_jetson_https_allowed_but_other_hosts_need_https(self):
        self.assertEqual(relay.jetson_url('https://100.64.96.104:8443/'), 'https://100.64.96.104:8443')
        self.assertEqual(relay.jetson_url('http://127.0.0.1:8800'), 'http://127.0.0.1:8800')
        for bad in ('http://100.64.96.104:8443/', 'https://user@host:8443/', 'https://host:8443/x'):
            with self.assertRaises(ValueError):
                relay.jetson_url(bad)

    def test_stale_reply_is_skipped_and_scores_complete(self):
        clock = iter(range(100, 10_000))
        frames = iter((stamp, 'cam', b'jpg', [0, 0, 9, 9], False) for stamp in range(1, 100))
        replies = [{'phase': 'stress', 'id': 'S'}]

        def query(url, **_):
            if url.endswith('/api/worker'):
                return replies[0]
            stamp = float(_['headers']['X-Timestamp'])
            return {'score': None, 'stale': True} if stamp == 1 else {'timestamp': stamp, 'score': 70., 'face_id': 3}
        args = type('Args', (), {'coordinator': 'http://127.0.0.1:8794', 'camera': 'c', 'require_score': False, 'jetson': 'https://j:8443'})
        with patch('stress_relay.query', side_effect=query), patch('stress_relay.fresh_frame', side_effect=lambda *a: next(frames)), \
                patch('stress_relay.time.time', return_value=100), patch('stress_relay.time.monotonic', side_effect=lambda: next(clock)), \
                patch('stress_relay.time.sleep'):
            result = relay.measure(args, 'w', 'j', 'S', 1000)
        self.assertEqual(result['status'], 'completed')
        self.assertEqual(result['index'], 70.)


if __name__ == '__main__':
    unittest.main()
