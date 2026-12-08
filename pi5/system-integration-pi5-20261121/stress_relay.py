"""Pi 5: forward fresh JPEGs only during a consented measurement."""
import argparse
import json
import math
import os
import ssl
import time
import urllib.error
import urllib.request
from urllib.parse import urlsplit


MAX_IMAGE = 2_000_000
MIN_SAMPLES = 8


def loopback_url(value):
    url = urlsplit(value)
    if url.scheme != 'http' or url.hostname != '127.0.0.1' or not url.port or url.username or url.path not in ('', '/') or url.query or url.fragment:
        raise ValueError('URLは http://127.0.0.1:ポート を指定してください')
    return value.rstrip('/')


def jetson_url(value):
    """The SSH-forwarded loopback port, or the Jetson's HTTPS server directly (certificate via --jetson-ca)."""
    url = urlsplit(value)
    if url.scheme == 'https' and url.hostname and not (url.username or url.query or url.fragment) and url.path in ('', '/'):
        return value.rstrip('/')
    return loopback_url(value)


class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *_args, **_kwargs):
        return None


OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}), NoRedirect())


def read(url, *, headers=None, data=None, limit=8192, timeout=4):
    request = urllib.request.Request(url, data=data, headers=headers or {})
    with OPENER.open(request, timeout=timeout) as response:
        body = response.read(limit + 1)
        if len(body) > limit:
            raise ValueError('応答データが上限を超えました')
        return body


def query(url, **options):
    data = json.loads(read(url, **options))
    if not isinstance(data, dict):
        raise ValueError('JSON応答が不正です')
    return data


def fresh_frame(camera, last_stamp, camera_session):
    before = query(camera + '/status')
    stamp = before.get('capture_stamp')
    session = before.get('session_id')
    if not before.get('fresh') or type(stamp) not in (float, int) or not -0.25 <= time.time() - stamp <= 2:
        return None
    if not isinstance(session, str) or not session or (camera_session is not None and session != camera_session):
        raise ValueError('カメラが再接続されました')
    if stamp <= last_stamp:
        return None
    jpeg = read(camera + '/frame.jpg', limit=MAX_IMAGE)
    after = query(camera + '/status')
    if not after.get('fresh') or before.get('analysis_seq') is None or any(
        before.get(key) != after.get(key) for key in ('capture_stamp', 'session_id', 'analysis_seq')
    ):
        return None
    if not jpeg.startswith(b'\xff\xd8') or not jpeg.endswith(b'\xff\xd9'):
        raise ValueError('JPEGの形式が不正です')
    return stamp, session, jpeg


def measure(args, token, jetson_token, identifier, deadline):
    worker_headers = {'Authorization': 'Bearer ' + token}
    stamp = 0.0
    camera_session = face_id = None
    samples = []
    started = time.monotonic()
    first_sample = None
    while time.time() < deadline - 2:
        state = query(args.coordinator + '/api/worker', headers=worker_headers)
        if state.get('phase') != 'stress' or state.get('id') != identifier:
            return None
        try:
            frame = fresh_frame(args.camera, stamp, camera_session)
        except (OSError, TimeoutError):
            frame = None
        if frame is None:
            if time.monotonic() - started > 12 and not stamp:
                return {'status': 'unavailable'}
            time.sleep(0.2)
            continue
        stamp, camera_session, jpeg = frame
        if time.time() >= deadline - 2:
            break
        try:
            result = query(args.jetson + '/', data=jpeg, headers={
                'Content-Type': 'image/jpeg', 'X-Token': jetson_token,
                'X-Timestamp': repr(stamp), 'X-Session-ID': identifier
            }, timeout=13)
        except urllib.error.HTTPError as exc:
            if exc.code == 503:
                time.sleep(0.6)
                continue
            raise
        if result.get('stale'):  # the HTTPS server drops a frame older than one it already scored
            continue
        if result.get('timestamp') != stamp:
            raise ValueError('撮影時刻が応答と一致しません')
        score = result.get('score')
        if score is not None:
            person = result.get('face_id')
            if type(score) not in (float, int) or not math.isfinite(score) or not 0 <= score <= 100 or type(person) is not int:
                raise ValueError('Jetsonの推定結果が不正です')
            if face_id is not None and face_id != person:
                raise ValueError('測定中に対象が変わりました')
            face_id = person
            if first_sample is None:
                first_sample = time.monotonic()
            samples.append(score)
            if len(samples) >= MIN_SAMPLES and time.monotonic() - first_sample >= 10:
                return {'status': 'completed', 'index': round(sum(samples) / len(samples), 2), 'samples': len(samples)}
        else:
            # Require a new continuous sample window after face loss.
            samples = []
            first_sample = None
        time.sleep(0.2)
    return {'status': 'unavailable'}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--coordinator', default='http://127.0.0.1:8794', type=loopback_url)
    parser.add_argument('--camera', default='http://127.0.0.1:8772', type=loopback_url)
    parser.add_argument('--jetson', default='http://127.0.0.1:8800', type=jetson_url)
    parser.add_argument('--jetson-ca', help='HTTPSで直接つなぐときの自己署名証明書(cert.pem)')
    parser.add_argument('--once', action='store_true', help='1回の測定後に終了。Jetson側も1人ずつ再起動する')
    args = parser.parse_args()
    if args.jetson.startswith('https:'):
        global OPENER
        context = ssl.create_default_context(cafile=args.jetson_ca or None)
        OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}), NoRedirect(),
                                             urllib.request.HTTPSHandler(context=context))
    token = os.environ.get('MIRS_WORKER_TOKEN', '')
    jetson_token = os.environ.get('STRESS_TOKEN', '')
    if min(len(token), len(jetson_token)) < 24:
        parser.error('MIRS_WORKER_TOKENとSTRESS_TOKENに24文字以上を設定してください')
    seen = None
    headers = {'Authorization': 'Bearer ' + token}
    while True:
        try:
            state = query(args.coordinator + '/api/worker', headers=headers)
        except (OSError, ValueError):
            time.sleep(1)
            continue
        identifier = state.get('id')
        if state.get('phase') != 'stress' or not identifier or seen == identifier:
            time.sleep(0.5)
            continue
        seen = identifier
        try:
            result = measure(args, token, jetson_token, identifier, state['deadline'])
        except (OSError, ValueError, TimeoutError) as exc:
            print('Measurement stopped:', type(exc).__name__, flush=True)
            result = {'status': 'error'}
        if result is not None:
            try:
                query(args.coordinator + '/api/stress-result', data=json.dumps({'id': identifier, **result}).encode(),
                      headers={**headers, 'Content-Type': 'application/json'})
            except (OSError, ValueError):
                print('Coordinator did not accept the result; it cannot advance this session with this result.', flush=True)
        if args.once:
            break


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
