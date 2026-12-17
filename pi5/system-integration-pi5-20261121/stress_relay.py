"""Pi 5: forward fresh JPEGs only during a consented measurement."""
import argparse
import json
import math
import os
import ssl
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path
from urllib.parse import urlsplit


MAX_IMAGE = 2_000_000
MIN_SAMPLES = 8
WINDOW_SECONDS = 10
GAZE_SECONDS = 2.0  # this long facing the robot ends the measurement with what it has, so the approach starts
GAZE_GAP = 2.0  # facing frames further apart than this start the count again


def loopback_url(value):
    url = urlsplit(value)
    if url.scheme != 'http' or url.hostname != '127.0.0.1' or not url.port or url.username or url.path not in ('', '/') or url.query or url.fragment:
        raise ValueError('URLは http://127.0.0.1:ポート を指定してください')
    return value.rstrip('/')


def camera_url(value):
    """The local head camera, or the Jetson's (MIRS_CAMERA_HOST, set by run.py) when it does the recognition."""
    host = os.environ.get('MIRS_CAMERA_HOST')
    url = urlsplit(value)
    if host and url.scheme == 'http' and url.hostname == host and url.port and url.path in ('', '/'):
        return value.rstrip('/')
    return loopback_url(value)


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


def status_path():
    return '/head-status' if os.environ.get('MIRS_CAMERA_HOST') else '/status'


class GazeWatch(threading.Thread):
    """Adds up the seconds the person faces the robot, polling the camera on its own so that the sum does not
    wait for the stress server's round trips (those run in measure(), in parallel)."""

    def __init__(self, camera):
        super().__init__(daemon=True)
        self.camera, self.seconds, self.last, self.stopped = camera, 0., None, threading.Event()

    def run(self):
        while not self.stopped.wait(.1):
            try:
                status = query(self.camera + status_path(), timeout=1)
            except (OSError, ValueError):
                continue
            stamp = status.get('capture_stamp')
            if not status.get('fresh') or type(stamp) not in (float, int) or stamp == self.last:
                continue
            if status.get('facing_robot') is True:
                self.seconds = self.seconds + stamp - self.last if self.last is not None and 0 < stamp - self.last <= GAZE_GAP else 0.
                self.last = stamp


def fresh_frame(camera, last_stamp):
    """The tracked head of a frame newer than the last one sent: only the area around the face the camera
    follows (and judges the gaze of) goes to the Jetson, cut from the native-resolution image. The image may
    be a frame or two newer than the stamp: the Jetson only needs the order kept, so it is sent anyway.
    Returns (stamp, session, None, None, facing) when that frame has no head; facing is the camera's gaze check."""
    status = query(camera + status_path())
    stamp = status.get('capture_stamp')
    session = status.get('session_id')
    if not status.get('fresh') or type(stamp) not in (float, int) or stamp <= last_stamp:
        return None
    box = status.get('head_box')
    facing = status.get('facing_robot') is True
    if not box:
        return stamp, session, None, None, facing
    jpeg = read(camera + '/head.jpg', limit=MAX_IMAGE)
    if not jpeg.startswith(b'\xff\xd8') or not jpeg.endswith(b'\xff\xd9'):
        raise ValueError('JPEGの形式が不正です')
    return stamp, session, jpeg, list(box), facing


CAMERA = 'Jetsonのカメラ' if os.environ.get('MIRS_CAMERA_HOST') else '測定用カメラ'


def gazed(gaze, samples):
    """The result once the person has faced the robot for GAZE_SECONDS, else None."""
    if gaze.seconds < GAZE_SECONDS:
        return None
    if samples:
        result = {'status': 'completed', 'index': round(sum(samples) / len(samples), 2), 'samples': len(samples)}
        log(f"{GAZE_SECONDS:g}秒こちらを向いたため完了: 平均 {result['index']} ({len(samples)}件)")
        return result
    log(f'{GAZE_SECONDS:g}秒こちらを向いたため、値なしで接近へ進みます')
    return {'status': 'gazed'}


def log(text):
    print(f"[ストレス測定] {time.strftime('%H:%M:%S')} {text}", flush=True)


FRAME_LOG = Path(__file__).resolve().with_name('data')  # next to the server's session records


def record(identifier, row):
    """One line per frame sent: capture / send / reply times (epoch seconds) to check the delay later.
    A full disk must not stop the measurement, so a failed write is only reported once."""
    try:
        FRAME_LOG.mkdir(mode=0o700, exist_ok=True)
        with (FRAME_LOG / f'stress-frames-{identifier}.jsonl').open('a', encoding='utf-8') as output:
            output.write(json.dumps(row, ensure_ascii=False) + '\n')
    except OSError as exc:
        if not getattr(record, 'failed', False):
            record.failed = True
            log(f'送信記録を書けません: {exc}')


def measure(args, token, jetson_token, identifier, deadline):
    gaze = GazeWatch(args.camera)
    gaze.start()
    try:
        return collect(args, token, jetson_token, identifier, deadline, gaze)
    finally:
        gaze.stopped.set()


def collect(args, token, jetson_token, identifier, deadline, gaze):
    worker_headers = {'Authorization': 'Bearer ' + token}
    stamp = 0.0
    camera_session = face_id = None
    samples = []
    first_sample = None
    shown = 0.
    counts = dict(sent=0, no_head=0, no_face=0, stale=0, loading=0, no_frame=0)
    first_head_logged = False
    response_seconds = None
    waited = 0.  # last frame: seconds from capture to the Jetson's reply

    def report():
        """Every 2 s while no values are being collected, so a silent stall shows what it is waiting on."""
        nonlocal shown
        if samples or time.monotonic() - shown < 2:
            return
        shown = time.monotonic()
        timing = (f'送信から応答まで {response_seconds:.2f}秒、撮影から応答まで {waited:.2f}秒'
                  if response_seconds is not None else '評価サーバーの応答待ち')
        log(f"評価サーバーへ{counts['sent']}枚送信 / カメラに顔なし {counts['no_head']} / 評価サーバーで顔なし {counts['no_face']} / 古い {counts['stale']} / "
            f"準備中 {counts['loading']} / 新しい映像なし {counts['no_frame']} / こちらを向いて {gaze.seconds:.1f}秒 ({timing})")
    log(f'開始(同じ人の値が{MIN_SAMPLES}件以上・{WINDOW_SECONDS:g}秒続くか、{GAZE_SECONDS:g}秒こちらを向けば完了、'
        f'制限 {deadline - time.time():.0f}秒)')

    def restart(reason):
        nonlocal samples, first_sample
        if samples:
            log(f'{reason}。{len(samples)}件を捨てて数え直します')
        samples, first_sample = [], None

    while time.time() < deadline - 2:
        state = query(args.coordinator + '/api/worker', headers=worker_headers)
        if state.get('phase') != 'stress' or state.get('id') != identifier:
            log('測定画面が終わったため中止しました')
            return None
        done = None if args.require_score else gazed(gaze, samples)
        if done:
            return done
        try:
            frame = fresh_frame(args.camera, stamp)
        except (OSError, TimeoutError):
            frame = None
        if frame is None:
            # The measuring camera is slow to start: wait for it until the deadline rather than giving up.
            if not stamp and time.monotonic() - shown >= 5:
                log(f'{CAMERA}の映像を待っています')
                shown = time.monotonic()
            elif stamp:
                counts['no_frame'] += 1
                report()
            time.sleep(0.2)
            continue
        if not stamp:
            log(f'{CAMERA}の映像が届きました')
        if camera_session is not None and frame[1] != camera_session:
            restart('カメラが再接続されました')
        stamp, camera_session, jpeg, box, _ = frame
        if not first_head_logged and box:
            first_head_logged = True
            log(f'人物の初検出（{CAMERA}が顔を検出） セッション={identifier} 撮影時刻={stamp:.3f}')
        if jpeg is None:  # the camera found no head in this frame: nothing to send
            counts['no_head'] += 1
            record(identifier, {'capture': stamp, 'status': 'no_head'})
            report()
            time.sleep(0.2)
            continue
        if time.time() >= deadline - 2:
            break
        counts['sent'] += 1
        row = {'capture': stamp, 'sent': round(time.time(), 3), 'bytes': len(jpeg), 'head_box': box}
        try:
            result = query(args.jetson + '/', data=jpeg, headers={
                'Content-Type': 'image/jpeg', 'X-Token': jetson_token,
                'X-Timestamp': repr(stamp), 'X-Session-ID': identifier
            }, timeout=13)
        except Exception as exc:
            row.update(replied=round(time.time(), 3), status=f'{type(exc).__name__}: {exc}')
            record(identifier, row)
            if isinstance(exc, urllib.error.HTTPError) and exc.code == 503:
                counts['loading'] += 1
                report()
                time.sleep(0.6)
                continue
            raise
        row['replied'] = round(time.time(), 3)
        done = None if args.require_score else gazed(gaze, samples)  # the sum ran during the upload
        if done:
            return done
        first_reply = response_seconds is None
        response_seconds = row['response_seconds'] = round(row['replied'] - row['sent'], 3)
        waited = row['replied'] - stamp
        if first_reply:
            log(f'評価サーバーの初回応答 セッション={identifier} 応答時刻={row["replied"]:.3f} '
                f'送信から応答まで {response_seconds:.2f}秒、撮影から応答まで {waited:.2f}秒')
        score = result.get('score')
        row.update(status='stale' if result.get('stale') else 'score' if score is not None else 'no_face',
                   score=score, face_id=result.get('face_id'))
        record(identifier, row)
        if result.get('stale'):  # the HTTPS server drops a frame older than one it already scored
            counts['stale'] += 1
            report()
            continue
        if result.get('timestamp') != stamp:
            raise ValueError('撮影時刻が応答と一致しません')
        if score is not None:
            person = result.get('face_id')
            if type(score) not in (float, int) or not math.isfinite(score) or not 0 <= score <= 100 or type(person) is not int:
                raise ValueError('Jetsonの推定結果が不正です')
            if face_id is not None and face_id != person:
                restart(f'対象が人物ID {face_id} から {person} に変わりました')
            face_id = person
            if first_sample is None:
                first_sample = time.monotonic()
                log(f'人物ID {person} の値を集め始めました')
            samples.append(score)
            elapsed = time.monotonic() - first_sample
            if len(samples) >= MIN_SAMPLES and elapsed >= WINDOW_SECONDS:
                result = {'status': 'completed', 'index': round(sum(samples) / len(samples), 2), 'samples': len(samples)}
                log(f"完了: 平均 {result['index']} ({len(samples)}件)")
                return result
            if time.monotonic() - shown >= 2:
                log(f'人物ID {person}: {len(samples)}件 / {elapsed:.0f}秒 (最新の値 {score:.1f}、'
                    f'送信から応答まで {response_seconds:.2f}秒、撮影から応答まで {waited:.2f}秒)')
                shown = time.monotonic()
        else:  # the same face ID keeps its values across a face loss
            counts['no_face'] += 1
            report()
        time.sleep(0.2)
    log(f'制限時間までに完了しませんでした(集まった値 {len(samples)}件)' if stamp else
        f'制限時間までに{CAMERA}の映像が届きませんでした')
    return {'status': 'unavailable'}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--coordinator', default='http://127.0.0.1:8794', type=loopback_url)
    parser.add_argument('--camera', default=f"http://{os.environ.get('MIRS_CAMERA_HOST') or '127.0.0.1'}:{8786 if os.environ.get('MIRS_CAMERA_HOST') else 8772}", type=camera_url)
    parser.add_argument('--jetson', default='http://127.0.0.1:8800', type=jetson_url)
    parser.add_argument('--jetson-ca', help='HTTPSで直接つなぐときの自己署名証明書(cert.pem)')
    parser.add_argument('--once', action='store_true', help='1回の測定後に終了。Jetson側も1人ずつ再起動する')
    parser.add_argument('--require-score', action='store_true', help='Wait for stress samples even when gaze is confirmed')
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
            deadline = state['deadline']
            if args.require_score and deadline is None:
                deadline = time.time() + 180
            result = measure(args, token, jetson_token, identifier, deadline)
        except (OSError, ValueError, TimeoutError) as exc:
            log(f'エラーで中止しました: {type(exc).__name__}: {exc}')
            result = {'status': 'error'}
        if args.require_score and (not result or result.get('status') != 'completed'):
            seen = None
            time.sleep(1)
            continue
        if result is not None:
            try:
                query(args.coordinator + '/api/stress-result', data=json.dumps({'id': identifier, **result}).encode(),
                      headers={**headers, 'Content-Type': 'application/json'})
            except (OSError, ValueError):
                if args.require_score:
                    seen = None
                    time.sleep(1)
                print('Coordinator did not accept the result; it cannot advance this session with this result.', flush=True)
        if args.once:
            break


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
