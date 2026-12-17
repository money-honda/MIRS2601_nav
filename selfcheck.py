"""Start the standalone self-check and games on the Pi 5 desktop."""
import os
from pathlib import Path
import secrets
import shutil
import subprocess
import sys
import time
from urllib.error import URLError
from urllib.request import Request, urlopen

PI5 = Path(__file__).resolve().parent / 'pi5'
INTEGRATION = PI5 / 'system-integration-pi5-20261121'
sys.path[:0] = [str(PI5 / 'attention-look-around-20261121'), str(INTEGRATION)]
from run import CAMERA_HOST, approach_settings, desktop_env, kiosk_profile
from server import existing_coordinator


def main():
    browser = shutil.which('chromium') or shutil.which('chromium-browser')
    if not browser and os.access('/snap/bin/chromium', os.X_OK):
        browser = '/snap/bin/chromium'
    if not browser:
        raise SystemExit('Chromiumが見つかりません。')
    screen = desktop_env()
    if not screen:
        raise SystemExit('Pi 5のデスクトップにログインしてから実行してください。')

    profile = kiosk_profile(browser).with_name('mirs-selfcheck')
    command = [browser, '--kiosk', '--start-fullscreen', f'--user-data-dir={profile}',
               '--no-first-run', '--no-default-browser-check', '--disable-session-crashed-bubble']
    if screen.get('WAYLAND_DISPLAY'):
        command.append('--ozone-platform=wayland')
    command.append('http://127.0.0.1:8794/?standalone=1')

    settings = approach_settings()
    if not CAMERA_HOST or not settings.get('stress_url'):
        raise SystemExit('Jetsonのカメラと推定サーバーの設定を確認してください。')
    token = os.environ.get('STRESS_TOKEN') or Path(settings['stress_token_file']).expanduser().read_text().strip()
    if len(token) < 24:
        raise SystemExit('ストレス推定用のトークンを確認してください。')
    env = dict(os.environ, MIRS_WORKER_TOKEN=secrets.token_urlsafe(32))
    relay_command = [sys.executable, 'stress_relay.py', '--require-score', '--jetson', settings['stress_url']]
    if settings.get('stress_ca'):
        relay_command.extend(['--jetson-ca', str(Path(settings['stress_ca']).expanduser().resolve())])
    if existing_coordinator(8794):
        raise SystemExit('8794番ポートで別のセッションが起動しています。')
    server = subprocess.Popen(
        [sys.executable, 'server.py', '--mode', 'bench', '--enable-stress', '--unattended', '--no-ui-timeout'],
        cwd=INTEGRATION, env=env, start_new_session=True)
    relay = None
    window = None
    try:
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline:
            if server.poll() not in (None, 0):
                raise SystemExit('セルフチェック用サーバーを起動できませんでした。')
            state = existing_coordinator(8794)
            if state:
                if (state.get('mode') != 'bench' or state.get('stress_enabled') is not True
                        or state.get('no_ui_timeout') is not True):
                    raise SystemExit('8794番ポートで別のモードが起動しています。')
                break
            time.sleep(.2)
        else:
            raise SystemExit('セルフチェック用サーバーが応答しません。')

        if state.get('phase') in ('idle', 'finished'):
            request = Request(
                'http://127.0.0.1:8794/api/start',
                data=b'{}',
                headers={'Content-Type': 'application/json', 'Origin': 'http://127.0.0.1:8794'},
            )
            try:
                with urlopen(request, timeout=5) as reply:
                    reply.read()
            except URLError as error:
                raise SystemExit(f'セルフチェックを開始できませんでした: {error}') from error

        relay = subprocess.Popen(relay_command, cwd=INTEGRATION, start_new_session=True,
                                 env=dict(env, STRESS_TOKEN=token))
        window = subprocess.Popen(command, env=screen, start_new_session=True)
        print('セルフチェックを全画面で開きます。終了は Ctrl+C', flush=True)
        while window.poll() is None:
            if server.poll() not in (None, 0):
                raise SystemExit('サーバーが異常終了しました。')
            state = existing_coordinator(8794)
            if relay.poll() is not None:
                raise SystemExit('ストレス推定の中継が終了しました。')
            if state and state.get('phase') == 'finished':
                return
            time.sleep(.5)
        if window.returncode:
            raise SystemExit('Chromiumが異常終了しました。')
    except KeyboardInterrupt:
        pass
    finally:
        for child in (window, relay, server):
            if child and child.poll() is None:
                child.terminate()
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()


if __name__ == '__main__':
    main()
