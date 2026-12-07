"""Pi 5 session coordinator. Default mode simulates the robot and uses the real UI3."""
import argparse
from datetime import datetime, timezone
from errno import EADDRINUSE
import hmac
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import socket
import signal
import subprocess
import sys
import threading
import time
from urllib.parse import urlsplit
from uuid import uuid4


ROOT = Path(__file__).resolve().parent
SETTINGS = ROOT / 'settings.json'
SERVICE = 'mirs2601-integration'
MAX_STRESS_SECONDS = 180
SURVEY_SECONDS = 900
GAME_SECONDS = 600


def utc():
    return datetime.now(timezone.utc).isoformat()


class InvalidEvent(ValueError):
    pass


class SessionStore:
    def __init__(self, data_dir, mode, game_available, stress_enabled, *, record_answers=False, approach_enabled=False):
        self.directory = data_dir
        self.directory.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.mode = mode
        self.game_available = game_available
        self.stress_enabled = stress_enabled
        self.record_answers = record_answers
        self.approach_enabled = approach_enabled
        self.current = None
        self.lock = threading.Lock()

    def save(self, record):
        destination = self.directory / (record['id'] + '.json')
        temporary = destination.with_suffix('.tmp')
        fd = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
        with os.fdopen(fd, 'w', encoding='utf-8') as output:
            json.dump(record, output, ensure_ascii=False, indent=2, allow_nan=False)
        os.replace(temporary, destination)
        self.current = record

    def transition(self, record, phase, event, seconds=None):
        record['phase'] = phase
        record['events'] = record['events'] + [{'event': event, 'at': utc()}]
        record['deadline'] = None if seconds is None else time.time() + seconds
        self.save(record)

    def expire(self):
        current = self.current
        if current and current['deadline'] is not None and time.time() >= current['deadline']:
            record = dict(current)
            if record['phase'] == 'stress':
                record['stress'] = {'status': 'timeout'}
                self.transition(record, 'survey', 'stress_timeout', SURVEY_SECONDS)
            else:
                self.transition(record, 'finished', record['phase'] + '_timeout')

    def view(self):
        current = self.current or {}
        # Avoid sending stored answers or analysis values to the display.
        response = {key: current.get(key) for key in ('id', 'phase', 'deadline')}
        response['phase'] = current.get('phase', 'idle')
        response['game'] = current.get('game')
        response['stress'] = (current.get('stress') or {}).get('status')
        response['approach'] = current.get('approach')
        return {**response, 'service': SERVICE, 'mode': self.mode, 'stress_enabled': self.stress_enabled,
                'approach_enabled': self.approach_enabled,
                'game_available': self.game_available, 'record_answers': self.record_answers,
                'survey_completed': current.get('survey_completed', False),
                'survey_saved': bool(current.get('survey'))}

    def apply(self, action, args):
        self.expire()
        record = dict(self.current or {})
        phase = record.get('phase')
        if action == 'start':
            if phase not in (None, 'finished'):
                raise InvalidEvent('進行中のセッションがあります')
            record = {'id': uuid4().hex, 'mode': self.mode, 'started_at': utc(), 'events': [],
                      'approach': 'simulated' if self.mode == 'demo' else 'stationary_bench',
                      'survey_completed': False, 'stress': None}
            if self.stress_enabled:
                next_phase = 'consent'
            elif self.approach_enabled:
                next_phase = 'approach'
                record['approach'] = 'pending'
            else:
                next_phase = 'survey'
            seconds = None if next_phase == 'approach' else SURVEY_SECONDS
            self.transition(record, next_phase, 'session_started', seconds)
            return self.view()
        if not record or args.get('id') != record['id']:
            raise InvalidEvent('このセッションは終了しました')
        if action == 'survey' and record.get('survey_completed'):
            if self.record_answers and record['survey']['answers'] != args.get('answers'):
                raise InvalidEvent('別の回答がすでに記録されています')
            return self.view()
        if action == 'cancel' and phase != 'finished':
            if phase != 'approach_stopping':
                self.transition(record, 'approach_stopping' if phase == 'approach' else 'finished', 'cancelled')
        elif action == 'consent' and phase == 'consent' and type(args.get('allow')) is bool:
            if args['allow']:
                self.transition(record, 'stress', 'stress_consent_given', MAX_STRESS_SECONDS)
            else:
                record['stress'] = {'status': 'skipped'}
                self.transition(record, 'survey', 'stress_skipped', SURVEY_SECONDS)
        elif action == 'skip' and phase == 'stress':
            record['stress'] = {'status': 'cancelled'}
            self.transition(record, 'survey', 'stress_cancelled', SURVEY_SECONDS)
        elif action == 'stress-result' and phase == 'stress':
            if args.get('status') not in ('completed', 'unavailable', 'error'):
                raise InvalidEvent('測定状態が不正です')
            record['stress'] = {'status': args['status'], 'at': utc()}
            if args['status'] == 'completed':
                score = args.get('index')
                count = args.get('samples')
                if type(score) not in (int, float) or not 0 <= score <= 100 or type(count) is not int or not 8 <= count <= 1000:
                    raise InvalidEvent('測定データが不正です')
                record['stress'].update(index=score, samples=count)
            approach = self.approach_enabled and args['status'] == 'completed'
            self.transition(record, 'approach' if approach else 'survey', 'stress_' + args['status'],
                            None if approach else SURVEY_SECONDS)
        elif action == 'survey' and phase == 'survey':
            values = args.get('answers')
            if not isinstance(values, list) or len(values) != 20 or any(type(v) is not int or v not in (1, 2, 3, 4) for v in values):
                raise InvalidEvent('20問すべての有効な回答が必要です')
            record['survey_completed'] = True
            if self.record_answers:
                record['survey'] = {'instrument': 'ui3-20', 'at': utc(), 'answers': values, 'score': None}
            self.transition(record, 'offer' if self.game_available else 'finished', 'survey_completed',
                            SURVEY_SECONDS if self.game_available else None)
        elif action == 'game-choice' and phase == 'offer' and type(args.get('play')) is bool:
            if args['play']:
                game = args.get('game')
                if game not in ('Reversi', 'Tetrinu', 'Morio'):
                    raise InvalidEvent('ゲームを選んでください')
                record['game'] = game
            self.transition(record, 'game' if args['play'] else 'finished',
                            'game_accepted' if args['play'] else 'game_declined',
                            GAME_SECONDS if args['play'] else None)
        elif action == 'game-end' and phase == 'game':
            self.transition(record, 'finished', 'game_ended')
        else:
            raise InvalidEvent('現在の画面ではその操作を受け付けられません')
        return self.view()


ASSETS = {
    '/games/Reversi': ('content/Reversi_mirs_ver1.html', 'text/html; charset=utf-8'),
    '/games/Tetrinu': ('content/Tetrinu_mirs_ver1.3.html', 'text/html; charset=utf-8'),
    '/games/Morio': ('content/Morio_mirs_ver1.1.html', 'text/html; charset=utf-8'),
    '/': ('web/index.html', 'text/html; charset=utf-8'),
    '/app.js': ('web/app.js', 'text/javascript; charset=utf-8'),
    '/app.css': ('web/app.css', 'text/css; charset=utf-8'),
    '/survey-bridge.js': ('web/survey-bridge.js', 'text/javascript; charset=utf-8'),
    '/ui3': ('content/ui3.html', 'text/html; charset=utf-8'),
    '/standby': ('content/standby.html', 'text/html; charset=utf-8'),
    '/game': ('content/select.html', 'text/html; charset=utf-8'),
}
UI_ACTIONS = {'start', 'consent', 'skip', 'survey', 'cancel', 'game-choice', 'game-end'}


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_):
        return

    def setup(self):
        super().setup()
        self.connection.settimeout(10)

    def authorized_host(self):
        return self.headers.get('Host') == f'127.0.0.1:{self.server.server_port}'

    def worker_token_valid(self):
        actual = self.headers.get('Authorization', '').encode()
        expected = self.server.worker_token
        return bool(expected) and hmac.compare_digest(actual, b'Bearer ' + expected)

    def reply(self, status, body, mime='application/json; charset=utf-8', csp=None):
        if not isinstance(body, bytes):
            body = json.dumps(body, ensure_ascii=False, allow_nan=False).encode('utf-8')
        self.send_response(status)
        self.send_header('Content-Type', mime)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Referrer-Policy', 'no-referrer')
        self.send_header('Permissions-Policy', 'camera=(), microphone=(), gamepad=*')
        if csp:
            self.send_header('Content-Security-Policy', csp)
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if not self.authorized_host():
            return self.reply(403, {'error': 'Host拒否'})
        path = urlsplit(self.path).path
        state = self.server.state
        if path in ('/api/status', '/api/worker'):
            if path == '/api/worker' and not self.worker_token_valid():
                return self.reply(401, {'error': '認証が必要です'})
            with state.lock:
                state.expire()
                view = state.view()
            return self.reply(200, view)
        if path not in ASSETS:
            return self.reply(404, {'error': 'ファイルがありません'})
        file, mime = ASSETS[path]
        try:
            data = (ROOT / file).read_bytes()
            if path in ('/game', '/games/Morio'):
                name = 'game-select.js' if path == '/game' else 'morio-exit.js'
                bridge = (ROOT / 'web' / name).read_bytes()
                # TurboWarp's embedded runtime also contains this text.
                body, closing, tail = data.rpartition(b'</body>')
                data = body + b'<script>' + bridge + b'</script>' + closing + tail
        except FileNotFoundError:
            return self.reply(404, {'error': '未登録'})
        csp = None
        if path in ('/ui3', '/game') or path.startswith('/games/'):
            connect = "'self' data: blob:" if path == '/ui3' else "data: blob:"
            csp = ("default-src 'none'; script-src 'self' 'unsafe-inline' 'unsafe-eval' data: blob:; "
                   f"connect-src {connect}; img-src 'self' data: blob:; style-src 'unsafe-inline'; "
                   "media-src 'self' data: blob:; font-src 'self' data: blob:; worker-src blob:; "
                   "frame-ancestors 'self'; form-action 'none'; base-uri 'none'")
            if path != '/ui3':
                # The parent embeds the game with an opaque origin and Gamepad permission.
                csp = csp.replace("script-src 'self' ", "script-src ").replace("img-src 'self' ", "img-src ")
                csp = csp.replace("media-src 'self' ", "media-src ").replace("font-src 'self' ", "font-src ")
            if path == '/games/Morio':
                csp = csp.replace('connect-src data:', "connect-src 'self' data:")
        elif path == '/standby':
            csp = "default-src 'none'; style-src 'unsafe-inline'; frame-ancestors 'self'; base-uri 'none'"
        elif path == '/':
            csp = "default-src 'self'; frame-ancestors 'none'; object-src 'none'; base-uri 'none'"
        self.reply(200, data, mime, csp)

    def do_POST(self):
        if not self.authorized_host():
            return self.reply(403, {'error': 'Host拒否'})
        action = self.path.removeprefix('/api/')
        if action == 'stress-result':
            if not self.worker_token_valid():
                return self.reply(401, {'error': '認証が必要です'})
        elif action not in UI_ACTIONS or self.headers.get('Origin') != f'http://127.0.0.1:{self.server.server_port}':
            return self.reply(403, {'error': '操作を受け付けられません'})
        try:
            size = int(self.headers.get('Content-Length', '0'))
            if not 0 < size <= 4096 or self.headers.get_content_type() != 'application/json':
                raise ValueError()
            data = json.loads(self.rfile.read(size))
            if not isinstance(data, dict):
                raise ValueError()
        except (ValueError, OSError):
            return self.reply(400, {'error': 'JSONデータが不正です'})
        state = self.server.state
        try:
            with state.lock:
                view = state.apply(action, data)
        except InvalidEvent as exc:
            return self.reply(409, {'error': str(exc)})
        except OSError:
            return self.reply(500, {'error': '記録に失敗しました。空き容量と保存先を確認してください'})
        self.reply(200, view)


def existing_coordinator(port):
    """Check the local listener without making changes to its session."""
    connection = HTTPConnection('127.0.0.1', port, timeout=2)
    try:
        connection.request('GET', '/api/status')
        response = connection.getresponse()
        if response.status != 200:
            return None
        state = json.loads(response.read(4096))
        if not isinstance(state, dict) or state.get('service') != SERVICE:
            return None
        connection.request('GET', '/app.js')
        response = connection.getresponse()
        app = (ROOT / 'web/app.js').read_bytes()
        if response.status == 200 and response.read(len(app) + 1) == app:
            return state
    except (OSError, HTTPException, ValueError):
        return None
    finally:
        connection.close()
    return None


def load_record_answers(path=SETTINGS):
    try:
        data = json.loads(path.read_text(encoding='utf-8-sig'))
    except FileNotFoundError:
        return False
    if not isinstance(data, dict) or type(data.get('record_answers')) is not bool:
        raise ValueError('settings.json の record_answers を true または false にしてください')
    return data['record_answers']


def run_robot_flow(state, stopping, approach_runner=None):
    root = Path.home() / 'mirs260x_migration'
    trial = Path.home() / 'attention-look-around-20261121/run.py'
    commands = {
        'stress': [str(root / '.venvs/camera-pose-20261019/bin/python'),
                   str(root / 'updates/head-detail-test-20261113/preview.py')],
        'approach': ['bash', '-ec',
                     'source /opt/ros/jazzy/setup.bash && source install/setup.bash && '
                     'export ROS_DOMAIN_ID=90 RMW_IMPLEMENTATION=rmw_fastrtps_cpp '
                     'FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/tools/lidar-tailscale/fastdds.xml" && '
                     'exec python3 "$1" --drive --require-arrival', 'approach', str(trial)],
    }
    if approach_runner is not None:
        commands['approach'] = [str(approach_runner)]
    while not stopping.wait(.2):
        with state.lock:
            state.expire()
            snapshot = state.view()
            phase, identifier = snapshot['phase'], snapshot['id']
            if phase == 'approach_stopping':
                state.transition(dict(state.current), 'finished', 'approach_cancelled')
        if phase not in commands:
            continue
        try:
            with state.lock:
                current = state.view()
                if stopping.is_set() or (current['id'], current['phase']) != (identifier, phase):
                    continue
                cwd = approach_runner.parent if phase == 'approach' and approach_runner else root
                process = subprocess.Popen(commands[phase], cwd=cwd, stdin=subprocess.DEVNULL,
                                           start_new_session=True)
            with process as child:
                try:
                    while not stopping.wait(.15) and child.poll() is None:
                        with state.lock:
                            state.expire()
                            current = state.view()
                        if (current['id'], current['phase']) != (identifier, phase):
                            break
                finally:
                    if child.poll() is None:
                        try:
                            os.killpg(child.pid, signal.SIGINT)
                        except ProcessLookupError:
                            pass
                        try:
                            child.wait(timeout=8)
                        except subprocess.TimeoutExpired:
                            try:
                                os.killpg(child.pid, signal.SIGKILL)
                            except ProcessLookupError:
                                pass
                            child.wait()
                success = child.returncode == 0
        except OSError as error:
            print(f'{phase}: {error}', flush=True)
            success = False
        with state.lock:
            current = state.view()
            if (current['id'], current['phase']) != (identifier, phase) or stopping.is_set():
                continue
            record = dict(state.current)
            if phase == 'approach' and success:
                record['approach'] = 'arrived'
                state.transition(record, 'survey', 'approach_arrived', SURVEY_SECONDS)
            else:
                if phase == 'approach':
                    record['approach'] = 'failed'
                if phase == 'stress':
                    record['stress'] = {'status': 'error'}
                state.transition(record, 'finished', phase + '_failed')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', choices=('demo', 'bench'), default='demo')
    parser.add_argument('--port', type=int, default=8794)
    parser.add_argument('--data-dir', type=Path, default=ROOT / 'data')
    parser.add_argument('--enable-stress', action='store_true')
    parser.add_argument('--enable-approach', action='store_true')
    parser.add_argument('--approach-runner', type=Path, metavar='PATH',
                        help='到着・停止を確認できたときだけ終了コード0を返す実行ファイル')
    args = parser.parse_args()
    if args.enable_approach and args.mode != 'bench':
        parser.error('--enable-approach には --mode bench が必要です')
    runner = args.approach_runner
    if runner is not None:
        if not args.enable_approach:
            parser.error('--approach-runner には --enable-approach が必要です')
        runner = runner.expanduser().resolve()
        if not runner.is_file() or not os.access(runner, os.X_OK):
            parser.error('--approach-runner に実行可能なファイルを指定してください')
    try:
        record_answers = load_record_answers()
    except (OSError, ValueError) as error:
        parser.error(f'設定を読み込めません: {error}')
    token = os.environ.get('MIRS_WORKER_TOKEN', '').encode()
    if args.enable_stress and (args.mode != 'bench' or len(token) < 24):
        parser.error('Jetson連携にはbenchモードと24文字以上のMIRS_WORKER_TOKENが必要です')
    if not (ROOT / 'content/ui3.html').is_file():
        parser.error('content/ui3.htmlを準備してください（prepare_ui3.py）')
    try:
        server = ThreadingHTTPServer(('127.0.0.1', args.port), Handler)
    except OSError as error:
        if getattr(error, 'winerror', None) == 10013:
            # Windows may report access denied when another listener owns the port.
            try:
                with socket.create_connection(('127.0.0.1', args.port), timeout=1):
                    pass
            except OSError:
                parser.exit(1, f'{args.port}番ポートで待ち受けできません。別のポートを指定してください。\n')
        elif error.errno not in (EADDRINUSE, 10048):
            raise
        existing = existing_coordinator(args.port)
        if (
            existing and existing.get('mode') == args.mode
            and existing.get('stress_enabled') is args.enable_stress
            and existing.get('record_answers') is record_answers
            and not args.enable_approach
            and existing.get('approach_enabled') is False
            and not args.enable_stress and args.data_dir == ROOT / 'data'
        ):
            print(f'統合試験版は起動済みです。ブラウザーで http://127.0.0.1:{args.port}/ を開いてください。')
            return
        parser.exit(1, f'{args.port}番ポートは使用中です。別に起動する場合は --port 8795 を指定してください。\n')
    server.worker_token = token if args.enable_stress else b''
    with server:
        server.state = SessionStore(args.data_dir, args.mode, (ROOT / 'content/select.html').is_file(),
                                    args.enable_stress, record_answers=record_answers,
                                    approach_enabled=args.enable_approach)
        stopping = threading.Event()
        worker = threading.Thread(target=run_robot_flow, args=(server.state, stopping, runner))
        if args.enable_approach:
            worker.start()
        print(f'http://127.0.0.1:{server.server_port}/ ({args.mode}, record_answers={record_answers})', flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            stopping.set()
            if args.enable_approach:
                worker.join()


if __name__ == '__main__':
    main()
