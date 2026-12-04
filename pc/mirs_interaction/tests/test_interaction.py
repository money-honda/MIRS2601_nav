import ast
import copy
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
TEMP_ROOT = ROOT / 'tests/.runtime'
TEMP_ROOT.mkdir(exist_ok=True)
sys.path.insert(0, str(ROOT))
from interaction_config import load_config
from interaction_manager import InteractionManager, Conflict
from navigation_client import DemoNavigation, NavigationClient, NavigationError, Cancelled, validate_goal
from stress_analyzer import DemoAnalyzer, CommandAnalyzer, validate_result
from mental_detect_adapter import instrument, Samples, MeasurementComplete
from session_store import SessionStore
from web_server import make_server


class FlowTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(dir=TEMP_ROOT)
        self.cfg = load_config(ROOT / 'interaction_settings.json')
        self.cfg['data_dir'] = self.temp.name
        self.manager = InteractionManager(self.cfg, DemoNavigation(), DemoAnalyzer(), SessionStore(self.temp.name))

    def tearDown(self):
        self.manager.close()
        assert Path(self.temp.name).resolve().is_relative_to(TEMP_ROOT.resolve())
        self.temp.cleanup()

    def wait_state(self, state):
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            value = self.manager.snapshot()
            if value['state'] == state:
                return value
            time.sleep(.01)
        self.fail(str(self.manager.snapshot()))

    def survey(self):
        self.manager.start({'x': .3, 'y': 0})
        return self.wait_state('survey')

    def test_complete_flow_and_durable_record(self):
        s = self.survey()
        self.assertTrue(s['analysis']['simulated'])
        s = self.manager.submit_survey(s['session_id'], s['stage_token'], {'self_report_stress': 4})
        self.assertEqual(s['state'], 'offering')
        self.assertIsNone(s['content_url'])
        s = self.manager.decide(s['session_id'], s['stage_token'], True, 'tap_demo')
        self.assertEqual(s['state'], 'game')
        s = self.manager.finish_game(s['session_id'], s['stage_token'], {'completed': True})
        self.assertEqual(s['state'], 'finished')
        saved = json.loads((Path(self.temp.name) / s['session_id'] / 'session.json').read_text(encoding='utf-8'))
        self.assertTrue(saved['game_result']['completed'])
        self.assertNotIn('stage_token', saved)

    def test_decline_never_opens_game(self):
        s = self.survey()
        s = self.manager.submit_survey(s['session_id'], s['stage_token'], {})
        s = self.manager.decide(s['session_id'], s['stage_token'], False)
        self.assertEqual(s['state'], 'finished')
        self.assertIsNone(s['game_id'])

    def test_multiple_registered_games_and_survey_preference(self):
        self.cfg['games'].append({'id': 'second', 'title': '別のゲーム', 'html': 'other.html'})
        s = self.survey()
        s = self.manager.submit_survey(s['session_id'], s['stage_token'], {'preferred_game_id': 'second'})
        self.assertEqual(s['recommended_game_id'], 'second')
        s = self.manager.decide(s['session_id'], s['stage_token'], True, 'second')
        self.assertIn('/content/other.html?', s['content_url'])

    def test_late_duplicate_and_other_session_callbacks_rejected(self):
        s = self.survey()
        self.manager.submit_survey(s['session_id'], s['stage_token'], {})
        for sid, token in [(s['session_id'], s['stage_token']), ('old', s['stage_token'])]:
            with self.assertRaises(Conflict):
                self.manager.submit_survey(sid, token, {'stale': True})
        self.assertNotIn('stale', self.manager.snapshot()['survey'])

    def test_stage_order_start_twice_and_unknown_game_rejected(self):
        s = self.survey()
        with self.assertRaises(Conflict): self.manager.start({'x': 0, 'y': 0})
        with self.assertRaises(Conflict): self.manager.finish_game(s['session_id'], s['stage_token'], {})
        s = self.manager.submit_survey(s['session_id'], s['stage_token'], {})
        with self.assertRaises(ValueError): self.manager.decide(s['session_id'], s['stage_token'], True, '../bad')
        self.assertEqual(self.manager.snapshot()['state'], 'offering')

    def test_cancel_while_moving_does_not_analyze(self):
        s = self.manager.start({'x': 0, 'y': 0})
        self.manager.cancel(s['session_id'])
        s = self.wait_state('cancelled')
        self.assertIsNone(s['analysis'])

    def test_browser_disconnect_cancels(self):
        s = self.survey()
        self.manager.last_heartbeat = time.monotonic() - 10
        self.wait_state('cancelled')

    def test_camera_failure_does_not_start_survey(self):
        self.manager.analyzer = type('Broken', (), {'analyze': lambda *args: (_ for _ in ()).throw(ValueError('camera missing'))})()
        self.manager.start({'x': 0, 'y': 0})
        s = self.wait_state('error')
        self.assertIn('camera missing', s['message'])
        self.assertIsNone(s['survey'])

    def test_navigation_failure_does_not_open_camera(self):
        self.manager.navigator = type('Broken', (), {'navigate': lambda *args: (_ for _ in ()).throw(NavigationError('blocked'))})()
        self.manager.start({'x': 0, 'y': 0})
        s = self.wait_state('error')
        self.assertIsNone(s['analysis'])

    def test_config_live_requires_command_and_goals_finite(self):
        with self.assertRaises(ValueError): load_config(ROOT / 'interaction_settings.json', 'live')
        for goal in ({}, {'x': True, 'y': 0}, {'x': float('nan'), 'y': 0}):
            with self.assertRaises(ValueError): validate_goal(goal)


class CameraAdapterTests(unittest.TestCase):
    def test_hook_preserves_cleanup_and_original_samples(self):
        source = '''
cleanup = False
def main():
    global cleanup
    stress_history=[]
    try:
        for n in range(10):
            stress_history.append((n,n,1,30+n,'neutral',0,0,0,0,0,0))
    finally:
        cleanup = True
'''
        ticks = iter([0., 1., 2., 3.])
        samples = Samples(2, 3, lambda: next(ticks))
        namespace = {'_mirs_interaction_sample': samples.record}
        exec(compile(instrument(source), '<fixture>', 'exec'), namespace)
        with self.assertRaises(MeasurementComplete): namespace['main']()
        self.assertTrue(namespace['cleanup'])
        self.assertEqual(len(samples.rows), 3)

    def test_changed_upstream_shape_rejected(self):
        for source in ('def main(): pass', 'def other(): pass'):
            with self.assertRaises(ValueError): instrument(source)

    def test_camera_configuration_does_not_run_source_or_enable_live_mode(self):
        import configure_camera
        with tempfile.TemporaryDirectory(dir=TEMP_ROOT) as temp:
            temp = Path(temp)
            source = temp / 'peroson_detect.py'
            source.write_text('raise RuntimeError("must not execute")\ndef main():\n    stress_history=[]\n    stress_history.append((0,0,1,30,"",0,0,0,0,0,0))\n', encoding='utf-8')
            (temp / 'config.py').write_text('', encoding='utf-8')
            output = temp / 'local.json'
            with patch.object(sys, 'argv', ['configure_camera.py', '--source', str(source), '--output', str(output)]):
                configure_camera.main()
            configured = json.loads(output.read_text(encoding='utf-8'))
            self.assertEqual(configured['mode'], 'demo')
            self.assertTrue(Path(configured['analysis_command'][1]).is_file())

    def test_no_mixed_person_or_invalid_score(self):
        samples = Samples(10, 8)
        history = []
        samples.record(history, (0,0,1,30,'',0,0,0,0,0,0))
        with self.assertRaises(ValueError): samples.record(history, (1,1,2,30,'',0,0,0,0,0,0))
        with self.assertRaises(ValueError): samples.record(history, (1,1,1,float('nan'),'',0,0,0,0,0,0))

    def test_real_mode_rejects_simulated_missing_face_and_nan(self):
        good = {'face_detected': True, 'stress_index': 20, 'simulated': False, 'method': 'test'}
        self.assertEqual(validate_result(good)['stress_index'], 20)
        for changed in ({'simulated': True}, {'face_detected': False}, {'stress_index': float('nan')}):
            with self.assertRaises(ValueError): validate_result({**good, **changed})

    def test_external_command_and_timeout(self):
        cfg = load_config(ROOT / 'interaction_settings.json')
        cfg['analysis_command'] = ['{python}', '-c', 'import json; print(json.dumps(dict(face_detected=True,stress_index=12,method="fixture",simulated=False)))']
        with tempfile.TemporaryDirectory(dir=TEMP_ROOT) as temp:
            self.assertEqual(CommandAnalyzer(cfg).analyze(temp, lambda: None)['stress_index'], 12)
            cfg['analysis_timeout_s'] = .05
            cfg['analysis_command'] = ['{python}', '-c', 'import time; time.sleep(10)']
            with self.assertRaises(TimeoutError): CommandAnalyzer(cfg).analyze(temp, lambda: None)


class GatewayTests(unittest.TestCase):
    def client(self, statuses):
        client = NavigationClient('http://fixture')
        commands = []
        iterator = iter(statuses)
        last = statuses[-1]
        def request(op, body=None):
            nonlocal last
            commands.append(op)
            if op == 'status':
                last = next(iterator, last)
                return last
            if op == 'preview': return {'plan_id': 'p'}
            if op == 'start': return {'run_id': 'r', 'lease': 'l'}
            return {'ok': True}
        client.request = request
        return client, commands

    def status(self, **kw):
        return dict({'active': False, 'guard_fresh': True, 'updated_at': time.time(),
                     'state': 'idle', 'goal': [.3, 0], 'requested_linear_mps': 0}, **kw)

    def test_own_arrival_and_zero_settle_required(self):
        client, commands = self.client([self.status(), self.status(active=True, run_id='r'), self.status(state='arrived')])
        result = client.navigate({'x': .3, 'y': 0}, lambda: None)
        self.assertTrue(result['stop_command_confirmed'])
        self.assertIn('heartbeat', commands)
        self.assertNotIn('stop', commands)

    def test_fault_stops_owned_run(self):
        active = self.status(active=True, run_id='r')
        client, commands = self.client([self.status(), active, self.status(guard_fresh=False), active])
        with self.assertRaises(NavigationError): client.navigate({'x': .3, 'y': 0}, lambda: None)
        self.assertIn('stop', commands)

    def test_different_run_is_not_stopped(self):
        other = self.status(active=True, run_id='someone_else')
        client, commands = self.client([self.status(), other, other])
        with self.assertRaises(NavigationError): client.navigate({'x': .3, 'y': 0}, lambda: None)
        self.assertNotIn('stop', commands)

    def test_explicit_start_rejection_does_not_stop_another_run(self):
        client, commands = self.client([self.status(), self.status(active=True, run_id='other')])
        original = client.request
        def request(op, body=None):
            if op == 'start': raise NavigationError('already active')
            return original(op, body)
        client.request = request
        with self.assertRaises(NavigationError): client.navigate({'x': .3, 'y': 0}, lambda: None)
        self.assertNotIn('stop', commands)


class HttpTests(unittest.TestCase):
    wait_state = FlowTests.wait_state

    def setUp(self):
        FlowTests.setUp(self)
        self.server = make_server(self.manager, 0)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.base = f'http://127.0.0.1:{self.server.server_port}'
        with urllib.request.urlopen(self.base + '/api/token') as r: self.token = json.load(r)['token']

    def tearDown(self):
        self.server.shutdown(); self.server.server_close(); self.thread.join()
        FlowTests.tearDown(self)

    def post(self, path, body, headers=None):
        h = {'Origin': self.base, 'X-MIRS-Token': self.token, 'Content-Type': 'application/json'}
        if headers: h.update(headers)
        request = urllib.request.Request(self.base + path, json.dumps(body).encode(), h)
        with urllib.request.urlopen(request) as r: return json.load(r)

    def test_http_complete_flow(self):
        s = self.post('/api/start', {'goal': {'x': .3, 'y': 0}})['state']
        s = self.wait_state('survey')
        s = self.post('/api/survey', {'session_id': s['session_id'], 'stage_token': s['stage_token'], 'answers': {'answer': 3}})['state']
        s = self.post('/api/decision', {'session_id': s['session_id'], 'stage_token': s['stage_token'], 'play': True, 'game_id': 'tap_demo'})['state']
        s = self.post('/api/game-finished', {'session_id': s['session_id'], 'stage_token': s['stage_token'], 'result': {'taps': 5}})['state']
        self.assertEqual(s['state'], 'finished')

    def test_foreign_origin_token_and_traversal_rejected(self):
        for headers in ({'Origin': 'http://elsewhere'}, {'X-MIRS-Token': 'wrong'}):
            with self.assertRaises(urllib.error.HTTPError) as e: self.post('/api/start', {'goal': {'x': 0, 'y': 0}}, headers)
            self.assertEqual(e.exception.code, 403)
            e.exception.close()
        for path in ('/content/../../main.py', '/content/%2e%2e/main.py', '/content/..%5cmain.py'):
            with self.assertRaises(urllib.error.HTTPError) as e: urllib.request.urlopen(self.base + path)
            self.assertEqual(e.exception.code, 404)
            e.exception.close()


if __name__ == '__main__': unittest.main(verbosity=2)
