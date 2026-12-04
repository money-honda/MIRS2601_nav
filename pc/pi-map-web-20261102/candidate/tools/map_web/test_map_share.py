"""Exercise real HTTP gateways with a fake navigation backend; no ROS/SSH."""
import http.client
import importlib.util
import json
import threading
import time
import unittest
from pathlib import Path
from urllib.parse import urlencode


def load(name, filename):
    spec = importlib.util.spec_from_file_location(name, Path(__file__).with_name(filename))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


gateway = load('share_gateway', 'share_live_map.py')
local = load('share_test_upstream', 'loopback_map.py')


class ShareTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.calls = []

        def fake_nav(path, body=None):
            cls.calls.append((path, body))
            return 200, {'ok': True, 'plan_id': 'fake-plan', 'run_id': 'fake-run', 'lease': 'fake-lease'}

        local.nav_call = fake_nav
        cls.upstream = local.ThreadingHTTPServer(('127.0.0.1', 0), local.Handler)
        cls.server = gateway.ShareServer(('127.0.0.1', 0), '127.0.0.0/8', 'test-connection-code', cls.upstream.server_address)
        cls.host = cls.server.allowed_host
        for server in (cls.upstream, cls.server):
            threading.Thread(target=server.serve_forever, daemon=True).start()

    @classmethod
    def tearDownClass(cls):
        for server in (cls.server, cls.upstream):
            server.shutdown()
            server.server_close()

    def request(self, path='/', method='GET', body=None, headers=None):
        connection = http.client.HTTPConnection(*self.server.server_address, timeout=5)
        try:
            connection.request(method, path, body=body, headers={'Host': self.host, **(headers or {})})
            response = connection.getresponse()
            return response.status, dict(response.getheaders()), response.read()
        finally:
            connection.close()

    def login(self, code='test-connection-code'):
        status, headers, body = self.request('/share/login', 'POST', urlencode({'code': code}), {
            'Origin': 'http://' + self.host, 'Content-Type': 'application/x-www-form-urlencoded'})
        return status, headers, body

    def cookie(self):
        status, headers, _ = self.login()
        self.assertEqual(status, 303)
        return headers['Set-Cookie'].split(';')[0]

    def test_unauthenticated_cannot_read_data_or_control(self):
        count = len(self.calls)
        self.assertIn('接続コード'.encode(), self.request()[2])
        for path in ('/state', '/api/session', '/map_view.js'):
            self.assertEqual(self.request(path)[0], 401)
        for path in gateway.POST_PATHS:
            self.assertEqual(self.request(path, 'POST', '{}', {'Origin': 'http://' + self.host})[0], 401)
        self.assertEqual(len(self.calls), count)

    def test_login_and_live_page_assets_state(self):
        status, headers, _ = self.login()
        self.assertEqual(status, 303)
        self.assertNotIn('test-connection-code', headers['Set-Cookie'])
        self.assertIn('HttpOnly', headers['Set-Cookie'])
        self.assertIn('SameSite=Strict', headers['Set-Cookie'])
        cookie = headers['Set-Cookie'].split(';')[0]
        for path in ('/', '/map_view.js', '/state'):
            status, headers, body = self.request(path, headers={'Cookie': cookie})
            self.assertEqual(status, 200)
            self.assertEqual(headers['Cache-Control'], 'no-store')
            self.assertEqual(headers['X-Frame-Options'], 'DENY')
        state = json.loads(body)
        self.assertAlmostEqual(state['bridge_server_time'], time.time(), delta=2)

    def test_control_uses_fixed_loopback_origin_and_existing_csrf_token(self):
        cookie = self.cookie()
        token = json.loads(self.request('/api/session', headers={'Cookie': cookie})[2])['token']
        for op in ('preview', 'start', 'heartbeat', 'stop'):
            count = len(self.calls)
            status, _, _ = self.request('/api/nav/' + op, 'POST', '{"x":1,"y":2}', {
                'Cookie': cookie, 'Origin': 'http://' + self.host,
                'Content-Type': 'application/json', 'X-MIRS-Token': token})
            self.assertEqual(status, 200)
            self.assertEqual(self.calls[count], (op, {'x': 1, 'y': 2}))

    def test_bad_code_cookie_origin_host_token(self):
        self.assertEqual(self.login('wrong')[0], 403)
        self.assertEqual(self.request('/state', headers={'Cookie': 'MIRSMapShare=forged'})[0], 401)
        cookie = self.cookie()
        count = len(self.calls)
        for headers in ({'Host': 'evil.example'}, {'Origin': 'http://evil.example'}, {'X-MIRS-Token': 'wrong'}):
            base = {'Cookie': cookie, 'Origin': 'http://' + self.host, 'Content-Type': 'application/json', 'X-MIRS-Token': local.TOKEN}
            self.assertEqual(self.request('/api/nav/start', 'POST', '{}', {**base, **headers})[0], 403)
        self.assertEqual(len(self.calls), count)

    def test_only_map_routes_exposed(self):
        cookie = self.cookie()
        for path in ('/../MIRS.ps1', '/live-map-state.json', '/share_live_map.py', '/state?url=http://evil.example', 'http://evil.example/state'):
            self.assertEqual(self.request(path, headers={'Cookie': cookie})[0], 404)
        self.assertEqual(self.request('/api/nav/release', 'POST', '{}', {'Cookie': cookie, 'Origin': 'http://' + self.host})[0], 404)

    def test_expired_session_and_removed_network_are_rejected(self):
        self.assertFalse(self.server.valid_session('0.nonce.invalid'))
        cookie = self.cookie()
        original = self.server.network
        try:
            self.server.network = gateway.ipaddress.ip_network('192.168.1.0/24')
            self.assertEqual(self.request('/state', headers={'Cookie': cookie})[0], 403)
        finally:
            self.server.network = original

    def test_upstream_outage_does_not_claim_motion_success(self):
        # Port 0 cannot be connected to, and this test sends no navigation POST.
        cookie = self.cookie()
        original = self.server.upstream
        try:
            self.server.upstream = ('127.0.0.1', 0)
            status, _, body = self.request('/state', headers={'Cookie': cookie})
            self.assertEqual(status, 503)
            self.assertFalse(json.loads(body)['ok'])
        finally:
            self.server.upstream = original


if __name__ == '__main__':
    unittest.main()
