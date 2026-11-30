"""Loopback-only browser interface and completion API for trusted local HTML."""
import hmac
import json
import mimetypes
from pathlib import Path
import secrets
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote, urlsplit
from interaction_manager import Conflict


def make_server(manager, port=8790):
    token = secrets.token_urlsafe(32)
    assets = Path(__file__).resolve().parent / 'web'
    content = Path(manager.config['content_dir']).resolve()

    class Handler(BaseHTTPRequestHandler):
        def local(self):
            return self.headers.get('Host') in (f'localhost:{self.server.server_port}', f'127.0.0.1:{self.server.server_port}')

        def send(self, data, kind='application/json; charset=utf-8', code=200):
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('X-Frame-Options', 'SAMEORIGIN')
            self.end_headers()
            try:
                self.wfile.write(data)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def reply(self, obj, code=200):
            self.send(json.dumps(obj, ensure_ascii=False, allow_nan=False).encode('utf-8'), code=code)

        def do_GET(self):
            if not self.local():
                self.reply({'error': 'アクセス先を確認してください'}, 403)
                return
            path = unquote(urlsplit(self.path).path)
            if path == '/api/token':
                self.reply({'token': token})
                return
            if path == '/api/status':
                self.reply(manager.snapshot())
                return
            public = {'/': 'index.html', '/app.js': 'app.js', '/style.css': 'style.css', '/interaction-sdk.js': 'interaction-sdk.js'}
            if path in public:
                target = assets / public[path]
            elif path.startswith('/content/'):
                target = (content / path[len('/content/'):]).resolve()
                if not target.is_relative_to(content) or any(p.startswith('.') for p in Path(path).parts):
                    self.reply({'error': 'ファイルを開けません'}, 404)
                    return
            else:
                self.reply({'error': 'ページがありません'}, 404)
                return
            if not target.is_file():
                self.reply({'error': 'ファイルがありません'}, 404)
                return
            self.send(target.read_bytes(), mimetypes.guess_type(target.name)[0] or 'application/octet-stream')

        def do_POST(self):
            origin = self.headers.get('Origin')
            expected_origin = 'http://' + self.headers.get('Host', '')
            if (not self.local() or origin != expected_origin
                    or not hmac.compare_digest(self.headers.get('X-MIRS-Token', ''), token)
                    or self.headers.get('Content-Type', '').split(';')[0] != 'application/json'):
                self.reply({'error': '操作元を確認できません'}, 403)
                return
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= 65536:
                    raise ValueError('送信データは64KB以内です')
                body = json.loads(self.rfile.read(length), parse_constant=lambda x: (_ for _ in ()).throw(ValueError('有限の数値が必要です')))
                if not isinstance(body, dict):
                    raise ValueError('JSONオブジェクトを送信してください')
                op = urlsplit(self.path).path
                if op == '/api/start':
                    manager.start(body.get('goal'))
                elif op == '/api/heartbeat':
                    manager.heartbeat(body.get('session_id'))
                elif op == '/api/cancel':
                    manager.cancel(body.get('session_id'))
                elif op == '/api/survey':
                    manager.submit_survey(body.get('session_id'), body.get('stage_token'), body.get('answers'))
                elif op == '/api/decision':
                    manager.decide(body.get('session_id'), body.get('stage_token'), body.get('play'), body.get('game_id'))
                elif op == '/api/game-finished':
                    manager.finish_game(body.get('session_id'), body.get('stage_token'), body.get('result'))
                else:
                    self.reply({'error': '対応していない操作です'}, 404)
                    return
                self.reply({'ok': True, 'state': manager.snapshot()})
            except Conflict as exc:
                self.reply({'error': str(exc)}, 409)
            except (ValueError, KeyError, TypeError) as exc:
                self.reply({'error': str(exc)}, 400)
            except Exception:
                self.reply({'error': '処理を保存できませんでした。サーバーを確認してください'}, 500)

        def log_message(self, *args):
            pass

    server = ThreadingHTTPServer(('127.0.0.1', port), Handler)
    server.daemon_threads = True
    return server
