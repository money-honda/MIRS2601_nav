"""Authenticated LAN gateway to the existing loopback map/control service.

Only one explicitly selected IPv4 interface/subnet is shared. The ROS/SSH
endpoints stay on loopback; this process never connects to ROS or starts motion.
"""
import argparse
import hashlib
import hmac
import http.client
import ipaddress
import json
import secrets
import threading
import time
from http.cookies import CookieError, SimpleCookie
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs

COOKIE = 'MIRSMapShare'
SESSION_SECONDS = 8 * 60 * 60
MAX_RESPONSE = 32 * 1024 * 1024
GET_PATHS = {'/', '/index.html', '/map_view.js', '/state', '/api/session', '/api/walls', '/virtual_wall_ui.js'}
POST_PATHS = {'/api/nav/' + op for op in ('preview', 'start', 'stop', 'heartbeat', 'walls')}
PRIVATE_NETWORKS = tuple(map(ipaddress.ip_network, ('10.0.0.0/8', '172.16.0.0/12', '192.168.0.0/16')))


def login_page(error=False):
    message = 'パスワードが違います。もう一度入力してください。' if error else ''
    return ('''<!doctype html><html lang="ja"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MIRS2601 地図へ接続</title><style>
:root{color-scheme:light}*{box-sizing:border-box}body{margin:0;padding:24px;background:#f5f7fa;color:#182b40;font:16px/1.6 system-ui,sans-serif}
main{max-width:480px;margin:8vh auto;padding:24px;background:white;border:1px solid #d6dfe9;border-radius:12px}h1{font-size:24px;margin:0 0 16px}p{margin:0 0 16px}
label{display:block;font-weight:600}input,button{width:100%;min-height:48px;border-radius:8px;padding:10px 12px;font:inherit}input{margin:8px 0 16px;border:1px solid #718096}button{border:0;background:#075bc5;color:white;font-weight:700;cursor:pointer}
:focus-visible{outline:3px solid #075bc5;outline-offset:3px}#error{color:#a31d2d}small{display:block;margin-top:16px}</style>
<main><h1>MIRS2601 地図へ接続</h1><p>設定済みのパスワードを入力してください。</p>
<form method="post" action="/share/login"><label for="code">パスワード</label>
<input id="code" name="code" type="password" required maxlength="128" autocomplete="current-password" aria-describedby="error" autofocus>
<p id="error" role="alert">''' + message + '''</p><button type="submit">地図を開く</button></form>
<small>接続後は走行操作も使えます。移動開始前に機体の周囲を確認してください。</small></main></html>''').encode('utf-8')


class ShareServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, address, network, code, upstream=('127.0.0.1', 8766)):
        self.network = ipaddress.ip_network(network, strict=False)
        self.code = code
        self.session_secret = secrets.token_bytes(32)
        self.upstream = upstream
        self.attempts = {}
        self.attempt_lock = threading.Lock()
        super().__init__(address, Handler)
        self.allowed_host = f'{address[0]}:{self.server_port}'

    def session(self):
        expiry = str(int(time.time()) + SESSION_SECONDS)
        nonce = secrets.token_hex(16)
        payload = expiry + '.' + nonce
        signature = hmac.new(self.session_secret, payload.encode(), hashlib.sha256).hexdigest()
        return payload + '.' + signature

    def valid_session(self, value):
        try:
            expiry, nonce, signature = value.split('.')
            payload = expiry + '.' + nonce
            expected = hmac.new(self.session_secret, payload.encode(), hashlib.sha256).hexdigest()
            return time.time() < int(expiry) <= time.time() + SESSION_SECONDS + 1 and hmac.compare_digest(signature, expected)
        except (ValueError, TypeError):
            return False

    def allow_attempt(self, address):
        now = time.monotonic()
        with self.attempt_lock:
            self.attempts = {key: value for key, value in self.attempts.items() if now - value[0] < 60}
            start, count = self.attempts.get(address, (now, 0))
            self.attempts[address] = (start, count + 1)
            return count < 10


class Handler(BaseHTTPRequestHandler):
    def setup(self):
        super().setup()
        self.connection.settimeout(5)

    def send_body(self, status, data, mime='application/json; charset=utf-8', extra=()):
        self.send_response(status)
        for key, value in [('Content-Type', mime), ('Content-Length', str(len(data))),
                           ('Cache-Control', 'no-store'), ('X-Content-Type-Options', 'nosniff'),
                           ('X-Frame-Options', 'DENY'), ('Referrer-Policy', 'same-origin'), *extra]:
            self.send_header(key, value)
        self.end_headers()
        try:
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            pass

    def error(self, status, message):
        self.send_body(status, json.dumps({'ok': False, 'error': message}, ensure_ascii=False).encode('utf-8'))

    def valid_peer(self):
        hosts = self.headers.get_all('Host', [])
        if hosts != [self.server.allowed_host] or ipaddress.ip_address(self.client_address[0]) not in self.server.network:
            self.error(403, '共有先のアドレスから接続してください')
            return False
        return True

    def authenticated(self):
        try:
            cookie = SimpleCookie(self.headers.get('Cookie', ''))
            return COOKIE in cookie and self.server.valid_session(cookie[COOKIE].value)
        except (ValueError, CookieError):
            return False

    def read_body(self):
        if self.headers.get('Transfer-Encoding') or len(self.headers.get_all('Content-Length', [])) != 1:
            raise ValueError('invalid length')
        size = int(self.headers['Content-Length'])
        if not 0 < size < (65536 if self.path == '/api/nav/walls' else 8192):
            raise ValueError('invalid size')
        data = self.rfile.read(size)
        if len(data) != size:
            raise ValueError('incomplete request')
        return data

    def proxy(self, body=None):
        connection = http.client.HTTPConnection(*self.server.upstream, timeout=9)
        headers = {'Host': '127.0.0.1:8766'}
        if body is not None:
            # Only authenticated same-origin requests reach this fixed upstream.
            headers.update({'Origin': 'http://127.0.0.1:8766', 'Content-Type': 'application/json',
                            'X-MIRS-Token': self.headers.get('X-MIRS-Token', '')})
        try:
            connection.request('POST' if body is not None else 'GET', self.path, body=body, headers=headers)
            response = connection.getresponse()
            data = response.read(MAX_RESPONSE + 1)
            if len(data) > MAX_RESPONSE:
                raise ValueError('response too large')
            self.send_body(response.status, data, response.getheader('Content-Type', 'application/json'))
        except (OSError, ValueError, http.client.HTTPException):
            self.error(503, '共有元PCでMIRS.ps1 viewを起動し、Piとの接続を確認してください')
        finally:
            connection.close()

    def do_GET(self):
        if not self.valid_peer():
            return
        if self.path not in GET_PATHS:
            self.error(404, 'ページがありません')
            return
        if not self.authenticated():
            if self.path in ('/', '/index.html'):
                self.send_body(200, login_page(), 'text/html; charset=utf-8')
            else:
                self.error(401, 'パスワードの入力が必要です。画面を開き直してください')
            return
        self.proxy()

    def do_POST(self):
        # Consume the bounded body before returning an error: closing a Windows
        # TCP socket with unread POST data can discard the error response.
        try:
            body = self.read_body()
        except (ValueError, OSError):
            self.error(400, '入力を確認してください')
            return
        if not self.valid_peer():
            return
        if self.headers.get_all('Origin', []) != ['http://' + self.server.allowed_host]:
            self.error(403, '共有画面から操作してください')
            return
        if self.path != '/share/login' and self.path not in POST_PATHS:
            self.error(404, '操作がありません')
            return
        if self.path != '/share/login' and not self.authenticated():
            self.error(401, 'パスワードの入力が必要です。画面を開き直してください')
            return
        mime = self.headers.get('Content-Type', '').split(';')[0]
        if self.path == '/share/login':
            if mime != 'application/x-www-form-urlencoded':
                self.error(400, '入力形式を確認してください')
                return
            if not self.server.allow_attempt(self.client_address[0]):
                self.error(429, '1分ほど待ってから接続してください')
                return
            try:
                codes = parse_qs(body.decode('utf-8'), max_num_fields=2).get('code', [])
                valid = len(codes) == 1 and secrets.compare_digest(codes[0].encode(), self.server.code.encode())
            except (ValueError, UnicodeDecodeError):
                valid = False
            if not valid:
                self.send_body(403, login_page(True), 'text/html; charset=utf-8')
                return
            cookie = f'{COOKIE}={self.server.session()}; Path=/; HttpOnly; SameSite=Strict; Max-Age={SESSION_SECONDS}'
            self.send_body(303, b'', extra=(('Location', '/'), ('Set-Cookie', cookie)))
            return
        if mime != 'application/json':
            self.error(400, '操作データが不正です')
            return
        self.proxy(body)

    def log_message(self, *args):
        # Do not persist connection codes, session cookies, or driving leases.
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bind', required=True, help='Explicit LAN IPv4 address')
    parser.add_argument('--netmask', required=True, help='Subnet mask of the selected interface')
    parser.add_argument('--port', type=int, default=8769)
    args = parser.parse_args()
    address = ipaddress.IPv4Address(args.bind)
    network = ipaddress.IPv4Network(f'{address}/{args.netmask}', strict=False)
    if not any(address in item and network.subnet_of(item) for item in PRIVATE_NETWORKS):
        parser.error('Select a private LAN IPv4 address and its actual subnet mask')
    if not 1024 <= args.port <= 65535:
        parser.error('Port must be between 1024 and 65535')
    code = secrets.token_urlsafe(12)
    with ShareServer((str(address), args.port), network, code) as server:
        print(f'共有URL: http://{server.allowed_host}/', flush=True)
        print(f'パスワード: {code}', flush=True)
        print('同じネットワークのPCでURLを開き、コードを入力してください。', flush=True)
        print('共有終了はCtrl+C。この画面を閉じると共有も終了します。', flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
