"""python3 jetson/camera/test_lan_gate.py : only /target-status and /face.jpg pass, with the camera's headers."""
import sys, threading, urllib.error, urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
import lan_gate


class Camera(BaseHTTPRequestHandler):
    def do_GET(self):
        self.send_response(200); self.send_header('X-Stamp', '1.5'); self.send_header('Content-Length', '2'); self.end_headers()
        self.wfile.write(b'ok')

    def log_message(self, *a): pass


def serve(server): threading.Thread(target=server.serve_forever, daemon=True).start(); return server.server_address[1]


camera = serve(ThreadingHTTPServer(('127.0.0.1', 0), Camera))
gate = serve(ThreadingHTTPServer(('127.0.0.1', 0), lan_gate.handler(camera)))
opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
with opener.open(f'http://127.0.0.1:{gate}/face.jpg') as r:
    assert r.read() == b'ok' and r.headers['X-Stamp'] == '1.5'
for path in ('/', '/frame.jpg', '/select'):
    try:
        opener.open(f'http://127.0.0.1:{gate}{path}'); raise SystemExit(f'{path} must be refused')
    except urllib.error.HTTPError as e:
        assert e.code == 404
print('OK')
