"""Hand only /target-status and /face.jpg of the loopback-only camera server to the robot LAN.

The camera server (preview.py) answers 127.0.0.1 only on purpose; this forwards just these GETs to it
and listens on one LAN address. Usage: lan_gate.py <LAN IP> <port>
"""
import sys
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.request import ProxyHandler, build_opener
from urllib.error import HTTPError

ALLOWED = ('/target-status', '/face.jpg', '/head-status', '/head.jpg')
HTTP = build_opener(ProxyHandler({}))


def handler(port):
    class Gate(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path not in ALLOWED:
                return self.send_error(404)
            try:
                response = HTTP.open(f'http://127.0.0.1:{port}{self.path}', timeout=2)
            except HTTPError as error:
                response = error
            except OSError:
                return self.send_error(502)
            with response:
                body = response.read(2_000_000)
                self.send_response(response.status if hasattr(response, 'status') else response.code)
                for name in ('Content-Type', 'Cache-Control', 'X-Stamp', 'X-Session', 'X-Person'):
                    if response.headers.get(name):
                        self.send_header(name, response.headers[name])
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

        def log_message(self, *args):
            pass
    return Gate


if __name__ == '__main__':
    while True:  # the LAN address may come up after this service starts: keep trying instead of dying silently
        try:
            server = ThreadingHTTPServer((sys.argv[1], int(sys.argv[2])), handler(int(sys.argv[2])))
            break
        except OSError as error:
            print(f'{sys.argv[1]}:{sys.argv[2]} を開けません({error})。再試行します', flush=True)
            time.sleep(2)
    server.serve_forever()
