"""Pi 5 session coordinator. Default mode simulates the robot and uses the real UI3."""
import argparse
from datetime import datetime, timezone
from errno import EADDRINUSE
import hmac
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
import re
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


def utc():
    return datetime.now(timezone.utc).isoformat()


class InvalidEvent(ValueError):
    pass


PHASE_LABELS = {'consent': '同意確認', 'stress': 'ストレス測定中', 'approach': '接近中', 'approach_stopping': '接近を停止中',
                'survey': 'アンケート', 'offer': 'ゲームの案内', 'game': 'ゲーム中', 'finished': 'セッション終了'}


class SessionStore:
    def __init__(self, data_dir, mode, game_available, stress_enabled, *, record_answers=False, approach_enabled=False,
                 unattended=False, no_ui_timeout=False):
        self.directory = data_dir
        self.directory.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.mode = mode
        self.game_available = game_available
        self.stress_enabled = stress_enabled
        self.record_answers = record_answers
        self.approach_enabled = approach_enabled
        # Unattended (robot): no consent screen; a measurement that finds nobody ends quietly, not in the survey.
        self.unattended = unattended
        self.no_ui_timeout = no_ui_timeout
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
        if self.no_ui_timeout and phase in ('consent', 'stress', 'survey', 'offer'):
            seconds = None
        record['deadline'] = None if seconds is None else time.time() + seconds
        self.save(record)
        stress = record.get('stress') or {}
        detail = f" (ストレス: {stress.get('status')}{', 値 ' + format(stress['index'], '.1f') if 'index' in stress else ''})" \
            if stress and phase in ('approach', 'survey', 'finished') else ''
        detail += f" (接近: {record['approach']})" if phase in ('survey', 'finished') and record.get('approach') in ('arrived', 'failed') else ''
        print(f"[進行] {time.strftime('%H:%M:%S')} {PHASE_LABELS.get(phase, phase)} ← {event}{detail}"
              + (f" / 制限 {seconds:.0f}秒" if seconds else ''), flush=True)

    def expire(self):
        current = self.current
        if current and current['deadline'] is not None and time.time() >= current['deadline']:
            record = dict(current)
            if record['phase'] == 'stress':
                record['stress'] = {'status': 'timeout'}
                self.transition(record, 'finished' if self.unattended else 'survey', 'stress_timeout',
                                None if self.unattended else SURVEY_SECONDS)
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
                'game_available': self.game_available, 'record_answers': self.record_answers,
                'no_ui_timeout': self.no_ui_timeout,
                'survey_completed': current.get('survey_completed', False),
                'survey_saved': bool(current.get('survey')),
                # Shown for a moment right after the survey is sent.
                'survey_score': current.get('survey_score'), 'stress_index': (current.get('stress') or {}).get('index')}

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
            if self.stress_enabled and self.unattended:
                self.transition(record, 'stress', 'stress_started_without_consent', MAX_STRESS_SECONDS)
            else:
                self.transition(record, 'consent' if self.stress_enabled else 'survey', 'session_started',
                                SURVEY_SECONDS)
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
            if args.get('status') not in ('completed', 'gazed', 'unavailable', 'error'):
                raise InvalidEvent('測定状態が不正です')
            record['stress'] = {'status': args['status'], 'at': utc()}
            if args['status'] == 'completed':
                score = args.get('index')
                count = args.get('samples')
                if type(score) not in (int, float) or not 0 <= score <= 100 or type(count) is not int or not 1 <= count <= 1000:
                    raise InvalidEvent('測定データが不正です')
                record['stress'].update(index=score, samples=count)
            # Whatever the value: 'gazed' is a person who faced the robot before any value came back.
            approach = self.approach_enabled and args['status'] in ('completed', 'gazed')
            if approach:
                self.transition(record, 'approach', 'stress_' + args['status'])
            elif self.unattended and args['status'] not in ('completed', 'gazed'):
                self.transition(record, 'finished', 'stress_' + args['status'])
            else:
                self.transition(record, 'survey', 'stress_' + args['status'], SURVEY_SECONDS)
        elif action == 'survey' and phase == 'survey':
            values = args.get('answers')
            if not isinstance(values, list) or len(values) != 6 or any(type(v) is not int or v not in (1, 2, 3, 4) for v in values):
                raise InvalidEvent('6問すべての有効な回答が必要です')
            record['survey_completed'] = True
            # STAI-6: calm, upset, tense, relaxed, content, worried; calm/relaxed/content are reverse-scored. 20 (calm) to 80.
            record['survey_score'] = round(sum(5 - v if i in (0, 3, 4) else v for i, v in enumerate(values)) * 20 / 6, 1)
            if self.record_answers:
                record['survey'] = {'instrument': 'stai6', 'at': utc(), 'answers': values, 'score': record['survey_score']}
            offer_games = self.game_available and bool(game_files())
            self.transition(record, 'offer' if offer_games else 'finished', 'survey_completed',
                            SURVEY_SECONDS if offer_games else None)
        elif action == 'game-choice' and phase == 'offer' and type(args.get('play')) is bool:
            if args['play']:
                game = args.get('game')
                if not isinstance(game, str) or game not in game_files():
                    raise InvalidEvent('ゲームを選んでください')
                record['game'] = game
            self.transition(record, 'game' if args['play'] else 'finished',
                            'game_accepted' if args['play'] else 'game_declined')
        elif action == 'game-return' and phase == 'game':
            self.transition(record, 'offer', 'game_returned', SURVEY_SECONDS)
        elif action == 'game-end' and phase == 'game':
            self.transition(record, 'finished', 'game_ended')
        else:
            raise InvalidEvent('現在の画面ではその操作を受け付けられません')
        return self.view()


# Keep the D1-30 URLs for the original games. New games use the filename stem.
ORIGINAL_GAMES = {'reversi': 'Reversi', 'tetrinu': 'Tetrinu', 'morio': 'Morio', 'ping': 'Ping', 'mine': 'Mine',
                  'mochi': 'mochi'}


def game_files():
    games = {}
    for file in sorted((ROOT / 'games').glob('*.html')):
        if (re.fullmatch(r'[a-z0-9][a-z0-9_-]*\.html', file.name)
                and not file.is_symlink() and file.is_file()):
            games[ORIGINAL_GAMES.get(file.stem, file.stem)] = file
    return games


ASSETS = {
    '/': ('web/index.html', 'text/html; charset=utf-8'),
    '/app.js': ('web/app.js', 'text/javascript; charset=utf-8'),
    '/app.css': ('web/app.css', 'text/css; charset=utf-8'),
    '/survey-bridge.js': ('web/survey-bridge.js', 'text/javascript; charset=utf-8'),
    '/ui3': ('content/survey.html', 'text/html; charset=utf-8'),
    '/standby': ('content/standby.html', 'text/html; charset=utf-8'),
    '/game': ('content/select.html', 'text/html; charset=utf-8'),
}
UI_ACTIONS = {'start', 'consent', 'skip', 'survey', 'cancel', 'game-choice', 'game-return', 'game-end'}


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
        custom_menu = False
        if path.startswith('/games/'):
            file = game_files().get(path[len('/games/'):])
            if file is None:
                return self.reply(404, {'error': 'Game not found'})
            mime = 'text/html; charset=utf-8'
        elif path in ASSETS:
            file, mime = ASSETS[path]
            if path == '/game':
                games = game_files()
                custom_menu = set(games) != set(ORIGINAL_GAMES.values())
                if custom_menu:
                    file = 'web/game-menu.html'
        else:
            return self.reply(404, {'error': 'File not found'})
        try:
            data = (ROOT / file).read_bytes()
            if custom_menu:
                # IDs contain only ASCII letters, numbers, hyphens and underscores.
                buttons = ''.join(f'<button data-game="{name}">{name}</button>' for name in games)
                data = data.replace(b'<!-- games -->', buttons.encode('ascii'))
            elif path == '/ui3':
                script = b'<script src="/survey-bridge.js"></script>'
                data = data.replace(b'</body>', script + b'</body>', 1)
            elif path == '/game' or path.startswith('/games/'):
                bridge = (ROOT / 'web' / ('game-select.js' if path == '/game' else 'game-exit.js')).read_bytes()
                # TurboWarp's embedded runtime also contains this text.
                body, closing, tail = data.rpartition(b'</body>')
                script = b'<script>' + bridge + b'</script>'
                data = body + script + closing + tail if closing else data + script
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
            if path.startswith('/games/'):  # the exit button reports to /api/game-end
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


def stop_process(child):
    if child is None or child.poll() is not None:
        return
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


def run_robot_flow(state, stopping, fake_approach=False):
    root = Path.home() / 'mirs260x_migration'
    trial = Path(__file__).resolve().parents[1] / 'attention-look-around-20261121/run.py'  # this repository's copy
    code = trial.parents[1] / 'mirs260x_migration'  # this repository's copy; its DDS profile knows the Jetson
    dds_profile = code / 'tools/lidar-tailscale/fastdds.xml'
    remote_camera = (code / 'tools/remote_sensing.flag').is_file()  # the Jetson runs the camera recognition
    camera_command = [str(root / '.venvs/camera-pose-20261019/bin/python'),
                      str(root / 'updates/head-detail-test-20261113/preview.py')]
    approach_command = (['bash', '-ec',
                         'source /opt/ros/jazzy/setup.bash && source install/setup.bash && '
                         'export ROS_DOMAIN_ID=90 RMW_IMPLEMENTATION=rmw_fastrtps_cpp '
                         'FASTRTPS_DEFAULT_PROFILES_FILE="$1" && '
                         'exec python3 "$2" --drive --require-arrival "${@:3}"', 'approach', str(dds_profile), str(trial)]
                        + (['--fake-approach'] if fake_approach else []))
    # The measuring camera is slow to start, so it stays on; it is closed only while the approach trial
    # needs the same USB camera.
    camera, camera_started = None, -math.inf
    try:
        while not stopping.wait(.2):
            with state.lock:
                state.expire()
                snapshot = state.view()
                phase, identifier = snapshot['phase'], snapshot['id']
                if phase == 'approach_stopping':
                    state.transition(dict(state.current), 'finished', 'approach_cancelled')
            if phase != 'approach':
                if not remote_camera and (camera is None or camera.poll() is not None) and time.monotonic() - camera_started > 5:
                    camera_started = time.monotonic()
                    try:
                        camera = subprocess.Popen(camera_command, cwd=root, stdin=subprocess.DEVNULL,
                                                  start_new_session=True)
                    except OSError as error:
                        print(f'camera: {error}', flush=True)
                        camera = None
                continue
            stop_process(camera)
            camera = None
            try:
                with state.lock:
                    current = state.view()
                    if stopping.is_set() or (current['id'], current['phase']) != (identifier, phase):
                        continue
                    process = subprocess.Popen(approach_command, cwd=root, stdin=subprocess.DEVNULL,
                                               env=dict(os.environ, MIRS_SESSION_ID=identifier),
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
                        stop_process(child)
                    success = child.returncode == 0
            except OSError as error:
                print(f'{phase}: {error}', flush=True)
                success = False
            with state.lock:
                current = state.view()
                if (current['id'], current['phase']) != (identifier, phase) or stopping.is_set():
                    continue
                record = dict(state.current)
                if success:
                    record['approach'] = 'arrived'
                    state.transition(record, 'survey', 'approach_arrived', SURVEY_SECONDS)
                else:
                    record['approach'] = 'failed'
                    state.transition(record, 'finished', 'approach_failed')
    finally:
        stop_process(camera)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', choices=('demo', 'bench'), default='demo')
    parser.add_argument('--port', type=int, default=8794)
    parser.add_argument('--data-dir', type=Path, default=ROOT / 'data')
    parser.add_argument('--enable-stress', action='store_true')
    parser.add_argument('--enable-approach', action='store_true')
    parser.add_argument('--unattended', action='store_true',
                        help='ロボット用: 同意画面を出さずに開始と同時にストレス測定へ進み、測定できなければセルフチェックに進まず終了する')
    parser.add_argument('--fake-approach', action='store_true',
                        help='接近は走行せずに到着したものとして扱い、アンケートへ進む(--enable-approach と併用)')
    parser.add_argument('--no-ui-timeout', action='store_true',
                        help='セルフチェックとゲーム選択の制限時間を無効にする')
    args = parser.parse_args()
    if args.enable_approach and not args.enable_stress:
        parser.error('--enable-approach には --enable-stress が必要です')
    if args.fake_approach and not args.enable_approach:
        parser.error('--fake-approach には --enable-approach が必要です')
    try:
        record_answers = load_record_answers()
    except (OSError, ValueError) as error:
        parser.error(f'設定を読み込めません: {error}')
    token = os.environ.get('MIRS_WORKER_TOKEN', '').encode()
    if args.enable_stress and (args.mode != 'bench' or len(token) < 24):
        parser.error('Jetson連携にはbenchモードと24文字以上のMIRS_WORKER_TOKENが必要です')
    if not (ROOT / 'content/survey.html').is_file():
        parser.error('content/survey.htmlを準備してください')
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
            and existing.get('no_ui_timeout', False) is args.no_ui_timeout
            and not args.enable_stress and args.data_dir == ROOT / 'data'
        ):
            print(f'統合試験版は起動済みです。ブラウザーで http://127.0.0.1:{args.port}/ を開いてください。')
            return
        parser.exit(1, f'{args.port}番ポートは使用中です。別に起動する場合は --port 8795 を指定してください。\n')
    server.worker_token = token if args.enable_stress else b''
    with server:
        server.state = SessionStore(args.data_dir, args.mode, (ROOT / 'content/select.html').is_file(),
                                    args.enable_stress, record_answers=record_answers,
                                    approach_enabled=args.enable_approach,
                                    unattended=args.unattended, no_ui_timeout=args.no_ui_timeout)
        stopping = threading.Event()
        worker = threading.Thread(target=run_robot_flow, args=(server.state, stopping, args.fake_approach))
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
