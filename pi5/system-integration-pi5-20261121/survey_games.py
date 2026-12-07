"""Open the survey and game flow on the Pi desktop."""
from http.server import ThreadingHTTPServer
import os
import shutil
import subprocess
import threading

from server import Handler, ROOT, SessionStore


def main():
    if not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        raise SystemExit('Pi 5のデスクトップ上でターミナルを開いて実行してください。')
    browser = shutil.which('chromium') or shutil.which('chromium-browser')
    if browser is None and os.access('/snap/bin/chromium', os.X_OK):
        browser = '/snap/bin/chromium'
    if browser is None:
        raise SystemExit('Chromiumをインストールしてください: sudo snap install chromium')
    with ThreadingHTTPServer(('127.0.0.1', 0), Handler) as server:
        server.worker_token = b''
        server.state = SessionStore(ROOT / 'data', 'bench', True, False, record_answers=False)
        from server import ASSETS
        pages = [file for path, (file, _) in ASSETS.items()
                 if path in ('/ui3', '/game') or path.startswith('/games/')]
        pages.append('web/game-select.js')
        missing = [file for file in pages if not (ROOT / file).is_file()]
        if missing:
            raise SystemExit('必要なファイルがありません: ' + ', '.join(missing))

        url = f'http://127.0.0.1:{server.server_port}/'
        server.state.apply('start', {})
        url += '?standalone=1'
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        try:
            print(url, flush=True)
            subprocess.run([browser, '--new-tab', url], check=True)
            worker.join()
        except KeyboardInterrupt:
            pass
        finally:
            server.shutdown()


if __name__ == '__main__':
    main()
