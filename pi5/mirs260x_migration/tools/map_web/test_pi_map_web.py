import gzip
import http.client
import ipaddress
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import pi_map_web as app


class PiMapTests(unittest.TestCase):
    def test_interfaces_include_lan_vpn_and_exclude_public_and_containers(self):
        def item(name, address, prefix=24):
            return {'ifname': name, 'flags': ['UP', 'LOWER_UP'], 'addr_info': [
                {'family': 'inet', 'scope': 'global', 'local': address, 'prefixlen': prefix}]}
        result = app.interfaces([item('wlan0', '172.25.16.157', 16), item('tailscale0', '100.110.57.46', 32),
                                 item('docker0', '172.18.0.1'), item('br-test', '172.19.0.1'),
                                 item('eth0', '8.8.8.8'), item('lo', '127.0.0.1', 8)])
        self.assertEqual(result, {'172.25.16.157': '172.25.0.0/16', '100.110.57.46': '100.64.0.0/10'})
        self.assertIn(ipaddress.ip_address('100.78.87.90'), ipaddress.ip_network(result['100.110.57.46']))

    def test_code_persists_without_logging_and_has_private_permissions(self):
        with tempfile.TemporaryDirectory() as folder, patch.object(app, 'CODE_FILE', Path(folder) / 'code'):
            first = app.access_code()
            self.assertEqual(first, app.access_code())
            self.assertGreaterEqual(len(first), 16)
            if app.os.name != 'nt':
                self.assertEqual(app.CODE_FILE.stat().st_mode & 0o777, 0o600)

    def test_cache_and_authenticated_gateway_use_pi_export_without_any_local_state_file(self):
        observed = time.time() - 10
        source = {'server_name': 'live_map_http_readonly', 'server_time': time.time(),
                  'received_at': observed, 'scan_received_at': observed, 'map_received_at': observed,
                  'map': {'info': {'width': 1, 'height': 1, 'resolution': .1}, 'data': [0]}, 'transforms': {}}

        class Exporter(BaseHTTPRequestHandler):
            def do_GET(self):
                data = gzip.compress(json.dumps(source).encode())
                self.send_response(200)
                self.send_header('Content-Encoding', 'gzip')
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            def log_message(self, *args):
                pass

        exporter = ThreadingHTTPServer(('127.0.0.1', 0), Exporter)
        cache = app.MapCache(f'http://127.0.0.1:{exporter.server_port}/state')
        local = app.bridge.ThreadingHTTPServer(('127.0.0.1', 0), app.local_handler(cache))
        gateway = app.ShareServer(('127.0.0.1', 0), '127.0.0.0/8', 'test-pi-access-code', local.server_address)
        for server in (exporter, local, gateway):
            threading.Thread(target=server.serve_forever, daemon=True).start()

        def request(path, method='GET', body=None, headers=None):
            connection = http.client.HTTPConnection(*gateway.server_address, timeout=3)
            connection.request(method, path, body, headers or {})
            response = connection.getresponse()
            result = response.status, dict(response.getheaders()), response.read()
            connection.close()
            return result
        try:
            cache.fetch()
            self.assertEqual(request('/state')[0], 401)
            status, headers, _ = request('/share/login', 'POST', 'code=test-pi-access-code', {
                'Origin': 'http://' + gateway.allowed_host, 'Content-Type': 'application/x-www-form-urlencoded'})
            self.assertEqual(status, 303)
            cookie = headers['Set-Cookie'].split(';')[0]
            status, _, raw = request('/state', headers={'Cookie': cookie})
            state = json.loads(raw)
            self.assertEqual(status, 200)
            self.assertEqual(state['web_server'], 'mirs_pi_map_web')
            self.assertEqual(state['map'], source['map'])
            self.assertEqual(state['received_at'], observed, 'Old observations became fresh while relayed')
            self.assertGreater(state['bridge_server_time'] - state['received_at'], 9)
            cache.url = 'http://127.0.0.1:0/state'
            with self.assertRaises(OSError):
                cache.fetch()
            self.assertEqual(cache.snapshot()['received_at'], observed)
        finally:
            for server in (gateway, local, exporter):
                server.shutdown()
                server.server_close()


if __name__ == '__main__':
    unittest.main()
