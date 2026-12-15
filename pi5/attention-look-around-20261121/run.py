"""MIRS2601 entry point. With no mode it runs the full flow (stress -> search/approach -> survey -> games,
then back to the start pose); --drive/--demo/--observe run the camera and approach trial on its own."""
import argparse
from getpass import getpass
import secrets
import shutil
from contextlib import ExitStack, contextmanager
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
from urllib.request import ProxyHandler, Request, build_opener

from home import go_home, wait_pose
from attention import Attention, HOLD_SECONDS, LookAround, observation
from stress_node import StressServer, check_url


SETTINGS_FILE = Path(__file__).resolve().parents[2] / 'approach_settings.json'  # at the repository top
DEFAULT_ROOT = Path('/home/mirs2601/mirs260x_migration')  # runtime: ROS install, logs, camera models and venv
CODE = Path(__file__).resolve().parents[1] / 'mirs260x_migration'  # approach code: this repository's copy
HTTP = build_opener(ProxyHandler({}))
_FLAG = DEFAULT_ROOT / 'tools/remote_sensing.flag'  # runtime copy (same file mirs_command.py checks); holds the Jetson's address
CAMERA_HOST = os.environ.get('MIRS_CAMERA_HOST') or (_FLAG.read_text().strip() if _FLAG.is_file() else None)
if CAMERA_HOST:  # the Jetson runs the camera recognition all the time; stress_node.py reads this too
    os.environ['MIRS_CAMERA_HOST'] = CAMERA_HOST


def startup_sound():
    """Play on the Pi 4 speaker through the LAN sink (SETUP.README.md). Never blocks the trial."""
    try:
        subprocess.Popen(['paplay', '-d', 'mirs_pi4', '/usr/share/sounds/freedesktop/stereo/complete.oga'],
                         stdin=subprocess.DEVNULL)
    except OSError as exc:
        print(f'起動音を鳴らせません: {exc}', flush=True)


def settings(code):
    path = code / 'updates/gaze-approach-test-20261113/gaze_settings.json'
    values = json.loads(path.read_text())
    yaw, pitch = values['max_yaw_deg'], values['max_pitch_deg']
    if any(type(v) not in (int, float) or not 0 < v < 90 for v in (yaw, pitch)):
        raise ValueError('顔向きの設定が不正です')
    return yaw, pitch


def approach_settings():
    """Settings changed on site, at the repository top (approach_settings.json)."""
    values = json.loads(SETTINGS_FILE.read_text(encoding='utf-8'))
    if type(values.get('require_high_stress')) is not bool:
        raise ValueError(f'{SETTINGS_FILE.name} の require_high_stress は true か false にしてください')
    if not all(isinstance(values.get(k, ''), str) for k in ('stress_url', 'stress_ca', 'stress_token_file')):
        raise ValueError(f'{SETTINGS_FILE.name} の stress_url・stress_ca・stress_token_file は文字列にしてください')
    return values


def apply_stress_settings(args, values):
    """Command-line options win; otherwise stress evaluation comes from approach_settings.json."""
    if args.stress_url or args.skip_stress or not values.get('stress_url'):
        return
    args.stress_url = values['stress_url']
    if values.get('stress_ca') and not args.stress_ca:
        args.stress_ca = Path(values['stress_ca']).expanduser()
    token_file = values.get('stress_token_file')
    if token_file and not os.environ.get('STRESS_TOKEN'):  # the token itself is never kept in the repository
        os.environ['STRESS_TOKEN'] = Path(token_file).expanduser().read_text(encoding='utf-8').strip()


def read_status(port, yaw, pitch, prefer=None):
    try:
        with HTTP.open(f'http://{CAMERA_HOST or "127.0.0.1"}:{port}/target-status', timeout=.25) as response:
            raw = response.read(65537)
        if len(raw) > 65536:
            raise ValueError('Camera status too large')
        status = json.loads(raw)
        if isinstance(status, dict) and status.get('fresh') is not True:
            why = f"{status.get('state')}: {status.get('message')}"
            if why != read_status.last:  # the camera side says why it has no image (e.g. no USB camera)
                read_status.last = why
                print(f'カメラ側の状態: {why}', flush=True)
        return observation(status, time.time(), yaw, pitch, prefer)
    except (OSError, ValueError) as error:
        if read_status.last != repr(error):
            read_status.last = repr(error)
            print(f'カメラ({CAMERA_HOST or "127.0.0.1"})の状態を取得できません: {error!r}', flush=True)
        return None, 'カメラの認識結果を待っています'


read_status.last = None


def free_port(start, tries=20):
    """First port from start that can be bound on localhost."""
    for port in range(start, min(start + tries, 65536)):
        with socket.socket() as probe:
            # Same rule as the camera server (ThreadingHTTPServer reuses the address): TIME-WAIT connections
            # left by the last run's status polling must not move the camera off its usual port.
            probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                probe.bind(('127.0.0.1', port))
                return port
            except OSError:
                continue
    raise RuntimeError(f'カメラ用の空きポートが見つかりません({start}から{tries}個)')


def port_owner(port):
    """Process listening on the port, as ss reports it (for the operator to stop a leftover camera)."""
    try:
        out = subprocess.run(['ss', '-ltnpH', f'sport = :{port}'], capture_output=True, text=True, timeout=2).stdout
    except (OSError, subprocess.SubprocessError):
        return '確認できません'
    return out.split('users:', 1)[-1].strip() if 'users:' in out else '他ユーザーの処理(確認できません)'


@contextmanager
def camera(args):
    if CAMERA_HOST:  # already running (and warmed up) on the Jetson: wait for its first answer only
        waited = False
        while True:
            try:
                HTTP.open(f'http://{CAMERA_HOST}:{args.camera_port}/target-status', timeout=1).close()
                break
            except OSError:
                if not waited:
                    print(f'Jetson({CAMERA_HOST})のカメラ認識を待っています', flush=True)
                    waited = True
                time.sleep(.5)
        yield None
        return
    preview = args.root / 'tools/camera_identity_approach/preview.py'
    python = args.root / '.venvs/camera-pose-20261019/bin/python'
    if not preview.is_file() or not python.is_file():
        raise RuntimeError('既存の人物認識カメラまたはPython環境がありません')
    port = free_port(args.camera_port)
    if port != args.camera_port:
        print(f'カメラ用ポート{args.camera_port}は使用中のため{port}を使います。'
              f'前回のカメラ処理が残っているとCPUを奪い、判定の遅れで止まる原因になります: '
              f'{port_owner(args.camera_port)}', flush=True)
        args.camera_port = port  # the stress node and the status reader use this too
    note = ''
    while True:
        devices = sorted(Path('/dev/v4l/by-id').glob('*-video-index0'))
        if len(devices) == 1:
            break
        current = 'USBカメラの接続を待っています。' if not devices else 'USBカメラを1台にしてください。'
        if current != note:
            print(current, flush=True)
            note = current
        time.sleep(.5)
    env = dict(os.environ, MIRS_SFACE_BACKEND='onnxruntime', MIRS_SELECTED_FACE_TRACKING='0',
               MIRS_SFACE_PROVENANCE=str(args.root/'updates/camera-approach-resume-20261031/sface-runtime-provenance.json'))
    env.pop('MIRS_STRESS_CAPTURE', None)
    if (args.stress_url or getattr(args, 'skip_stress', False)) and not args.search_only:
        env['MIRS_STRESS_CAPTURE'] = args.stress_capture  # also follows the evaluated face
    entry = Path(__file__).with_name('camera_entry.py')
    child = subprocess.Popen([str(python), str(entry), str(preview.parent), '--width', '1280', '--height', '720',
                              '--device', str(devices[0]), '--port', str(args.camera_port)],
                             cwd=args.root, stdin=subprocess.DEVNULL, env=env, start_new_session=True)
    try:
        yield child
    finally:
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=8)
            except subprocess.TimeoutExpired:
                child.terminate()
                child.wait(timeout=5)


@contextmanager
def stress_node(args):
    """Run the stress evaluation ROS 2 node alongside the camera when requested."""
    if not args.stress_url or args.search_only or getattr(args, 'skip_stress', False):
        yield
        return
    params = dict(url=args.stress_url, camera_port=args.camera_port,
                  window_sec=args.stress_seconds, threshold=args.stress_threshold)
    if args.stress_ca:
        params['ca_file'] = args.stress_ca.resolve()
    command = [sys.executable, str(Path(__file__).with_name('stress_node.py')), '--ros-args']
    for name, value in params.items():
        command += ['-p', f'{name}:={value}']
    child = subprocess.Popen(command, stdin=subprocess.DEVNULL, start_new_session=True)
    try:
        yield
    finally:
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=8)
            except subprocess.TimeoutExpired:
                child.kill()


def observe(args, child, angles):
    gate = Attention()
    last = None
    while True:
        if child is not None and child.poll() is not None:
            raise RuntimeError('人物認識カメラが終了しました')
        seen, reason = read_status(args.camera_port, *angles)
        gate.feed(seen, reason, time.time())
        label = (f'顔向きを確認中 {min(gate.seconds, HOLD_SECONDS):.1f} / {HOLD_SECONDS:.1f}秒'
                 if gate.current is not None else gate.reason)
        if label != last:
            print(label, flush=True)
            last = label
        if gate.lock(time.time()):
            print(f'合計{HOLD_SECONDS:g}秒の確認が成立しました。確認モードの接近条件を満たしました。', flush=True)
            return
        time.sleep(.04)


def demo(search_only=False):
    gate = Attention()
    look = LookAround()
    print('模擬: 起動 → 人を探しています')
    last_angular = 0.
    for frame in range(48):
        stamp = 90. + frame / 10
        blank = dict(fresh=True, detection_fresh=True, session_id='demo',
                     detection_stamp=stamp, people=[])
        look.feed(observation(blank, stamp)[0])
        if look.ready(stamp):
            angular = look.command(stamp)
            if angular != last_angular:
                label = '右へ旋回' if angular < 0 else '左へ旋回' if angular > 0 else '停止して確認'
                print('模擬: ' + label)
                last_angular = angular
    for frame in range(26):
        stamp = 100. + frame / 5
        row = {'fresh': True, 'detection_fresh': True, 'session_id': 'demo',
               'detection_stamp': stamp, 'people': [
                   {'person_id': 'DEMO', 'identity_state': 'confirmed', 'head_yaw_deg': 0, 'head_pitch_deg': 0,
                    'source_width': 1280, 'source_height': 720, 'face_bbox_xywh': [603, 145, 74, 90]}]}
        seen, reason = observation(row, stamp)
        if frame == 0:
            look.feed(seen)
            look.interrupt()
            print('模擬: 人物を検出 → 探索旋回を停止')
            if search_only:
                return
        gate.feed(seen, reason, stamp)
        if frame % 5 == 0:
            print(f'模擬: 同じ人の顔向き {gate.seconds:.1f} / {HOLD_SECONDS:.1f}秒')
    if not gate.lock(stamp):
        raise RuntimeError('Demo did not qualify')
    print('模擬: 接近開始')
    gate.feed(None, '対象者が顔をそらしました', stamp + .2)
    print(f'模擬: 停止 — {gate.reason}')


INTEGRATION = Path(__file__).resolve().parent.parent / 'system-integration-pi5-20261121'
SERVER_URL = 'http://127.0.0.1:8794/'


def reachable(port):
    with socket.socket() as probe:
        probe.settimeout(.5)
        return probe.connect_ex(('127.0.0.1', port)) == 0


def session_state():
    try:
        with HTTP.open(SERVER_URL + 'api/status', timeout=1) as response:
            return json.loads(response.read(65536))
    except (OSError, ValueError):
        return {}


DESKTOP_KEYS = ('DISPLAY', 'WAYLAND_DISPLAY', 'XDG_RUNTIME_DIR', 'DBUS_SESSION_BUS_ADDRESS', 'XAUTHORITY')


def desktop_env():
    """Environment for opening a window on the Pi's own screen, also when started over SSH."""
    if os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'):
        return dict(os.environ)
    # Borrow the display settings of a program already running on this user's desktop session.
    for proc in Path('/proc').iterdir():
        try:
            if not proc.name.isdigit() or proc.stat().st_uid != os.getuid():
                continue
            values = dict(item.split('=', 1) for item in (proc / 'environ').read_bytes().decode(errors='replace')
                          .split('\0') if '=' in item)
        except OSError:
            continue
        if values.get('WAYLAND_DISPLAY') or values.get('DISPLAY'):
            return dict(os.environ, **{key: values[key] for key in DESKTOP_KEYS if key in values})
    return None


# GNOME (Ubuntu desktop on the Pi 5) UI that can draw over or behind the kiosk: banners, lock screen, the
# Super-key overview, hot corner, dock, desktop icons, tiling assistant, tray icons and update pop-ups.
QUIET_DESKTOP = (
    ('org.gnome.desktop.notifications', 'show-banners', 'false'),
    ('org.gnome.desktop.screensaver', 'lock-enabled', 'false'),
    ('org.gnome.desktop.screensaver', 'idle-activation-enabled', 'false'),
    ('org.gnome.desktop.session', 'idle-delay', 'uint32 0'),
    ('org.gnome.settings-daemon.plugins.power', 'sleep-inactive-ac-type', "'nothing'"),
    ('org.gnome.mutter', 'overlay-key', "''"),
    ('org.gnome.desktop.interface', 'enable-hot-corners', 'false'),
    ('org.gnome.desktop.interface', 'enable-animations', 'false'),
    ('org.gnome.shell', 'disabled-extensions', "['ubuntu-dock@ubuntu.com', 'ding@rastersoft.com', "
                                               "'tiling-assistant@ubuntu.com', 'ubuntu-appindicators@ubuntu.com']"),
    ('com.ubuntu.update-notifier', 'no-show-notifications', 'true'),
)


def gsettings(env, *args):
    """stdout of gsettings, or None when it fails (key missing on this desktop, no session bus)."""
    try:
        done = subprocess.run(['gsettings', *args], env=env, stdin=subprocess.DEVNULL, capture_output=True,
                              text=True, timeout=5, check=False)
    except (OSError, subprocess.TimeoutExpired):
        return None
    return done.stdout.strip() if done.returncode == 0 else None


@contextmanager
def quiet_desktop(env):
    """Switch the desktop UI in QUIET_DESKTOP off while the flow runs; the previous values come back on exit.
    ponytail: a killed run (SIGKILL, power loss) leaves them off; rerunning and quitting with Ctrl+C restores."""
    saved = []
    for schema, key, value in QUIET_DESKTOP:
        old = gsettings(env, 'get', schema, key)
        if old is not None and old != value and gsettings(env, 'set', schema, key, value) is not None:
            saved.append((schema, key, old))
    try:
        yield
    finally:
        for schema, key, old in reversed(saved):
            gsettings(env, 'set', schema, key, old)


def kiosk_profile(browser):
    snap = '/snap/' in os.path.realpath(browser) or browser.startswith('/snap/')
    return Path.home() / ('snap/chromium/common/mirs-kiosk' if snap else '.cache/mirs-kiosk')


def kiosk_running(browser):
    found = subprocess.run(['pgrep', '-f', '--', f'--user-data-dir={kiosk_profile(browser)}'],
                           stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, check=False)
    return found.returncode == 0


def kiosk_browser(browser, env):
    """Full screen, no browser UI. Its own profile makes it a separate Chromium, so the flags apply even
    while another Chromium window is already open."""
    profile = kiosk_profile(browser)
    profile.mkdir(parents=True, exist_ok=True)
    # A kiosk left over from an interrupted run would only receive the URL as a new window: close it first.
    subprocess.run(['pkill', '-f', '--', f'--user-data-dir={profile}'], stdin=subprocess.DEVNULL, check=False)
    command = [browser, '--kiosk', '--start-fullscreen', f'--user-data-dir={profile}', '--no-first-run',
               '--no-default-browser-check', '--noerrdialogs', '--disable-session-crashed-bubble',
               '--disable-infobars', '--disable-features=Translate', '--overscroll-history-navigation=0',
               '--disable-pinch', '--password-store=basic']
    if env.get('WAYLAND_DISPLAY'):  # a native Wayland window; GNOME keeps it full screen over the panel and dock
        command.append('--ozone-platform=wayland')
    return subprocess.Popen(command + [SERVER_URL + '?kiosk=1'], stdin=subprocess.DEVNULL,
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=env, start_new_session=True)


def start_session():
    request = Request(SERVER_URL + 'api/start', data=b'{}', headers={
        'Content-Type': 'application/json', 'Origin': SERVER_URL.rstrip('/')})
    try:
        HTTP.open(request, timeout=2).close()
    except OSError:
        pass  # retried on the next poll


def production(args):
    """Start the drive stack, the integration server and the stress relay, then open the screen."""
    if not (INTEGRATION / 'server.py').is_file():
        raise RuntimeError(f'統合サーバーがありません: {INTEGRATION}')
    if reachable(8794):
        raise RuntimeError('8794番ポートが使用中です。先に起動した統合サーバーを終了してください')
    subprocess.run(['make', '-C', str(args.root), 'up'], check=True, stdin=subprocess.DEVNULL)
    home = wait_pose()
    print(f"初期位置を記録しました: x={home['x']:.2f} y={home['y']:.2f} 向き{math.degrees(home['a']):.0f}°", flush=True)
    stress_token = os.environ.get('STRESS_TOKEN') or getpass('STRESS_TOKEN(Jetson側と同じ値): ')
    if len(stress_token) < 24:
        raise ValueError('STRESS_TOKENは24文字以上が必要です')
    relay = [sys.executable, 'stress_relay.py']
    if args.stress_url:  # approach_settings.json: the Jetson's HTTPS server, no SSH forwarding needed
        relay += ['--jetson', args.stress_url] + (['--jetson-ca', str(Path(args.stress_ca).resolve())] if args.stress_ca else [])
        print(f'ストレス推定: {args.stress_url}', flush=True)
    elif not reachable(8800):
        print('注意: ストレス評価サーバーの設定(approach_settings.json の stress_url)も、Jetsonへの転送'
              '(127.0.0.1:8800)もありません。ストレス推定は失敗扱いになり、接近せずにアンケートへ進みます。', flush=True)
    # The server and the relay only talk to each other, so a fresh token per run is enough.
    env = dict(os.environ, MIRS_WORKER_TOKEN=secrets.token_urlsafe(32), STRESS_TOKEN=stress_token)
    server_command = [sys.executable, 'server.py', '--mode', 'bench', '--enable-stress', '--enable-approach', '--unattended']
    if args.fake_approach:
        server_command.append('--fake-approach')
    children = []
    kiosk = browser = None
    desktop = ExitStack()
    try:
        for command in (server_command, relay):
            children.append(subprocess.Popen(command, cwd=INTEGRATION, env=env, stdin=subprocess.DEVNULL,
                                             start_new_session=True))
        server = children[0]
        for _ in range(100):
            if server.poll() is not None:
                raise RuntimeError('統合サーバーが起動できませんでした')
            if reachable(8794):
                break
            time.sleep(.1)
        browser = shutil.which('chromium') or shutil.which('chromium-browser') or (
            '/snap/bin/chromium' if os.access('/snap/bin/chromium', os.X_OK) else None)
        screen = desktop_env()
        if browser and screen:
            desktop.enter_context(quiet_desktop(screen))
            kiosk = kiosk_browser(browser, screen)
            kiosk_checked = time.monotonic()
        else:
            print('Pi 5の画面が見つからないため、ブラウザーを開けませんでした。', flush=True)
        print(f'本番の流れを開始しました。画面: {SERVER_URL}  終了は Ctrl+C', flush=True)
        returned = None
        while all(child.poll() is None for child in children):
            time.sleep(.5)
            if kiosk is not None and time.monotonic() - kiosk_checked >= 5:
                kiosk_checked = time.monotonic()  # leaves Chromium time to start before the next look
                if not kiosk_running(browser):
                    print('画面のブラウザーが終了していたため、全画面で開き直します。', flush=True)
                    kiosk = kiosk_browser(browser, screen)
            session = session_state()
            phase = session.get('phase')
            if phase == 'idle' or (phase == 'finished' and session.get('id') == returned):
                start_session()  # no start button: begin at once, and again after each return home
            elif phase == 'finished' and session.get('id') is not None:
                returned = session['id']  # once per session, whether it worked or not
                print('セッションが終了しました。初期位置・向きへ戻ります。', flush=True)
                try:
                    go_home(home)
                    print('初期位置・向きに戻りました。', flush=True)
                except (OSError, ValueError, RuntimeError) as exc:
                    print(f'初期位置へ戻れませんでした: {exc}', flush=True)
        raise RuntimeError('統合サーバーまたは中継が終了しました')
    finally:
        if kiosk is not None:
            if kiosk.poll() is None:
                os.killpg(kiosk.pid, signal.SIGTERM)
            subprocess.run(['pkill', '-f', '--', f'--user-data-dir={kiosk_profile(browser)}'],
                           stdin=subprocess.DEVNULL, check=False)  # a relaunched one may be in another group
        desktop.close()  # desktop UI back on
        for child in children:
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
        for child in children:
            try:
                child.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)


def main():
    cli = argparse.ArgumentParser()
    mode = cli.add_mutually_exclusive_group()
    mode.add_argument('--demo', action='store_true', help='機器を使わず、模擬データで試す')
    mode.add_argument('--drive', action='store_true', help='実機で人物探索の旋回と、条件成立後の接近を行う')
    mode.add_argument('--observe', action='store_true', help='走行せず、カメラの顔向き判定(またはストレス判定)だけを確認する')
    cli.add_argument('--search-only', action='store_true', help='--demo または --drive で探索旋回だけを試す')
    cli.add_argument('--root', type=Path, default=DEFAULT_ROOT, help='既存のROS2作業フォルダー')
    cli.add_argument('--camera-port', type=int, default=8786)
    cli.add_argument('--stress-url', help='ストレス評価サーバーのURL。指定すると高ストレス判定後にだけ接近する')
    cli.add_argument('--stress-seconds', type=float, default=1.8, help='顔を確認してから判定するまでの秒数')
    cli.add_argument('--stress-threshold', type=float, default=66., help='接近する平均ストレス値(0～100)')
    cli.add_argument('--stress-capture', default='1920x1080', choices=('1920x1080', '1280x720'),
                     help='ストレス評価時のカメラ取得解像度')
    cli.add_argument('--stress-ca', type=Path, help='自己署名のサーバー証明書(cert.pem)')
    cli.add_argument('--skip-stress', action='store_true',
                     help='ストレス評価を使わず、顔向き確認だけで接近する(複数人から最大の顔を選ぶ処理は使う)')
    cli.add_argument('--stop-clearance', type=float,
                     help='接近を止める、ロボット外縁から周囲(LiDARの最も近い点)までの距離[m](0.3～5)。'
                          '省略時は approach_settings.json の stop_clearance_m、それも無ければ0.70。'
                          '既存の設定がこれより大きければそちらを使う')
    cli.add_argument('--require-arrival', action='store_true')
    cli.add_argument('--fake-approach', action='store_true',
                     help='接近条件が成立したら走行せずに到着したものとして扱う(接近以外の確認用。本番の流れか --drive で使う)')
    args = cli.parse_args()
    values = {} if args.demo else approach_settings()
    apply_stress_settings(args, values)
    if args.stop_clearance is None:
        args.stop_clearance = values.get('stop_clearance_m', .70)
    args.side_clearance = values.get('side_stop_clearance_m', .30)  # outside the front: stop only, no survey
    args.front_half_angle = values.get('front_half_angle_deg', 30)
    if args.stress_url:
        try:
            check_url(args.stress_url)
            StressServer(args.stress_url, args.stress_ca or '')
        except (OSError, ValueError) as exc:
            cli.error(str(exc))
    if not (1 <= args.stress_seconds <= 600 and 0 <= args.stress_threshold <= 100):
        cli.error('--stress-seconds は1～600、--stress-threshold は0～100を指定してください')
    if type(args.stop_clearance) not in (int, float) or not 0.3 <= args.stop_clearance <= 5:
        cli.error('停止距離(--stop-clearance または approach_settings.json の stop_clearance_m)は0.3～5(m)を指定してください')
    if type(args.side_clearance) not in (int, float) or not 0.05 <= args.side_clearance <= args.stop_clearance:
        cli.error('approach_settings.json の side_stop_clearance_m は0.05(m)以上で、前方の停止距離以下にしてください')
    if type(args.front_half_angle) not in (int, float) or not 5 <= args.front_half_angle <= 90:
        cli.error('approach_settings.json の front_half_angle_deg は5～90(度)を指定してください')
    if args.require_arrival and (not args.drive or args.search_only):
        cli.error('--require-arrival には接近走行を指定してください')
    if args.fake_approach and (args.demo or args.observe or args.search_only):
        cli.error('--fake-approach は本番の流れか --drive で使ってください(--search-only とは併用不可)')
    if not 1024 <= args.camera_port <= 65535:
        cli.error('カメラ用ポートは1024～65535を指定してください')
    if args.search_only and not (args.demo or args.drive):
        cli.error('--search-only には --demo または --drive を指定してください')
    if args.demo:
        return demo(args.search_only)
    args.root = args.root.resolve()
    if not (args.drive or args.observe):
        return production(args)
    angles = settings(CODE)
    startup_sound()
    if args.drive:
        from ros_trial import drive
        return drive(args, camera, angles)
    print('確認モード。カメラで人を探します。', flush=True)
    with camera(args) as child, stress_node(args):
        if args.stress_url:
            print('確認モード。走行せずにストレス判定を続けます。Ctrl+Cで終了します。', flush=True)
            child.wait()
        else:
            observe(args, child, angles)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130)
    except (OSError, RuntimeError, ValueError, ImportError, KeyError) as exc:
        raise SystemExit(f'起動・試験を終了しました: {exc}')
