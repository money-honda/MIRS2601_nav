"""Run the pinned GitHub estimator on a local port for one measurement session."""
import argparse
import hashlib
from http.server import ThreadingHTTPServer
import hmac
import os
from pathlib import Path
import re
import sys
import tempfile
import threading


PINNED_FILES = {
    'stress_server.py': '7593ba0117faf8e2e18c2d6b6aada36031666f1047af3f15a8ea6740bdb197fd',
    'peroson_detect.py': 'ac642df433d46a6f779996970350accf620c20b49754b6d22dc835455a8b93f0',
    'config.py': 'bf7f9523ddc93c48793b3e218752a2f9123e85fe6a182705b3516ef290cf62e5'
}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('repo', type=Path, help='GitHubソースのディレクトリ')
    parser.add_argument('--port', type=int, default=8000)
    args = parser.parse_args()
    token = os.environ.get('STRESS_TOKEN', '')
    if len(token) < 24:
        parser.error('STRESS_TOKENに24文字以上を設定してください')
    repo = args.repo.resolve()
    for name, expected in PINNED_FILES.items():
        if hashlib.sha256((repo / name).read_bytes()).hexdigest() != expected:
            parser.error(f'{name} が検証対象のGitHub版と一致しません')

    with tempfile.TemporaryDirectory(prefix='mirs-stress-') as scratch:
        os.environ['MIRS_DATA_DIR'] = scratch
        sys.path.insert(0, str(repo))
        import stress_server as upstream

        upstream.peroson_detect.RUN_MODE = 'run'
        upstream.peroson_detect.PersonStore.save = lambda *_a, **_kw: None
        upstream.peroson_detect.save_stress_report = lambda *_a, **_kw: None
        single_request = threading.Lock()
        session_id = None
        stopped = False

        class Handler(upstream.Handler):
            def setup(self):
                super().setup()
                self.connection.settimeout(13)

            def do_GET(self):
                self._send(404, {'error': 'use POST'})

            def _send(self, code, obj):
                nonlocal stopped
                if code == 504:
                    stopped = True
                super()._send(code, obj)

            def do_POST(self):
                nonlocal session_id, stopped
                if self.path != '/':
                    return self._send(404, {'error': 'unknown path'})
                if not hmac.compare_digest(self.headers.get('X-Token', '').encode(), token.encode()):
                    return self._send(401, {'error': 'unauthorized'})
                requested_id = self.headers.get('X-Session-ID', '')
                try:
                    if not re.fullmatch('[a-f0-9]{32}', requested_id) or not 0 < int(self.headers['Content-Length']) <= 2_000_000:
                        raise ValueError
                    if self.headers.get_content_type() != 'image/jpeg':
                        raise ValueError
                except (ValueError, TypeError):
                    return self._send(400, {'error': 'invalid session or frame'})
                if not single_request.acquire(blocking=False):
                    return self._send(429, {'error': 'one frame at a time'})
                try:
                    if stopped:
                        return self._send(409, {'error': 'restart required'})
                    if session_id is not None and requested_id != session_id:
                        return self._send(409, {'error': 'restart required for next participant'})
                    if not upstream.ready.is_set():
                        return self._send(503, {'error': 'loading'})
                    session_id = requested_id
                    try:
                        super().do_POST()
                    except (OSError, ValueError, upstream.cv2.error):
                        stopped = True
                finally:
                    single_request.release()

        with ThreadingHTTPServer(('127.0.0.1', args.port), Handler) as server:
            threading.Thread(target=server.serve_forever, daemon=True).start()
            print(f'Jetson: http://127.0.0.1:{server.server_port}/ (single session)', flush=True)
            upstream.peroson_detect.main(on_sample=upstream.on_sample, should_stop=upstream.should_stop,
                                         show_video=False, cap=upstream.QueueCap())


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
