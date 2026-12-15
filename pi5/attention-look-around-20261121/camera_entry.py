"""Start the existing preview with multi-person detection for this process only.

Adds GET /face.jpg: a square crop around the nearest confirmed face, taken from the
original capture frame (the stock /frame.jpg is 480px wide with boxes drawn on it).
"""
from dataclasses import replace
import json
import os
from pathlib import Path
import sys
import time

FACE_SIZE = 720        # fixed output so the estimator sees a constant image size
FACE_SCALE = 2.2       # crop side / face size
MAX_BYTES = 1_000_000
LOST_SECONDS = 5.0     # release the evaluated person after this long without their face
FULL_SEARCH_EVERY = 2  # every n-th miss also searches the whole frame
SFACE_THREADS = 2      # Pi 5, face ID alone: 1=71ms, 2=44ms, 3=39ms


def nearest_face(people):
    """Several people in view: the biggest (nearest) confirmed face, or None."""
    usable = [p for p in people if p.get('identity_state') == 'confirmed' and p.get('face_bbox_xywh') is not None]
    return max(usable, key=lambda p: p['face_bbox_xywh'][2] * p['face_bbox_xywh'][3], default=None)


def add_face_tracking(detector):
    """Once one person is confirmed, process only the area around their face.

    The crop comes from the full capture frame, so a distant face keeps all its pixels.
    ponytail: others are not detected while a face is followed; add a periodic
    full-frame people count if the approach has to notice bystanders.
    """
    detect = detector.PersonDetector.detect

    def follow(self, frame):
        lock = getattr(self, 'stress_lock', None)
        if lock:
            people = self.detect_selected_face(frame, lock['person'], lock['box'])
            if not people:
                lock['misses'] += 1
                if lock['misses'] % FULL_SEARCH_EVERY == 0:
                    people = [p for p in detect(self, frame) if p.get('person_id') == lock['person']
                              and p.get('identity_state') == 'confirmed' and p.get('face_bbox_xywh') is not None]
            if people:
                lock.update(box=people[0]['face_bbox_xywh'], seen=time.monotonic(), misses=0)
                return people
            if time.monotonic() - lock['seen'] <= LOST_SECONDS:
                return []
            self.stress_lock = None
            self.identity.release()
        people = detect(self, frame)
        person = nearest_face(people)  # evaluate and approach this one only
        if person:
            self.identity.select(person['person_id'])
            self.stress_lock = dict(person=person['person_id'], box=person['face_bbox_xywh'],
                                    seen=time.monotonic(), misses=0)
            return [person]
        return people

    detector.PersonDetector.detect = follow


MAX_YAW, MAX_PITCH = 45, 50  # same limits as gaze_settings.json (gaze-approach-test): facing the robot


def head_info(people, stamp, session):
    """Status for the stress relay: the nearest face's box, and whether it looks at the robot."""
    faces = [p for p in people if p.get('face_bbox_xywh') is not None]
    face = max(faces, key=lambda p: p['face_bbox_xywh'][2] * p['face_bbox_xywh'][3], default=None)
    info = dict(fresh=time.time() - stamp <= 2, capture_stamp=stamp, session_id=session, head_box=None, facing_robot=None)
    if face:
        x, y, w, h = face['face_bbox_xywh']
        yaw, pitch = face.get('head_yaw_deg'), face.get('head_pitch_deg')
        info.update(head_box=[round(x), round(y), round(x + w), round(y + h)],
                    facing_robot=None if yaw is None or pitch is None else abs(yaw) <= MAX_YAW and abs(pitch) <= MAX_PITCH)
    return info, face


def add_face_threads(features, ort):
    """The stock face ID runs ONNX on one thread; give it more for this process only."""
    init = features.FaceFeatures.__init__

    def threaded_init(self):
        session = ort.InferenceSession

        def threaded(model, sess_options, **kwargs):
            sess_options.intra_op_num_threads = SFACE_THREADS
            return session(model, sess_options=sess_options, **kwargs)

        ort.InferenceSession = threaded
        try:
            init(self)
        finally:
            ort.InferenceSession = session

    features.FaceFeatures.__init__ = threaded_init


def face_jpeg(frame, box):
    """Return a JPEG of at most MAX_BYTES around the face box (x, y, w, h)."""
    import cv2
    x, y, w, h = box
    rows, cols = frame.shape[:2]
    side = int(min(max(w, h) * FACE_SCALE, rows, cols))
    left = int(min(max(x + w / 2 - side / 2, 0), cols - side))
    top = int(min(max(y + h / 2 - side / 2, 0), rows - side))
    crop = cv2.resize(frame[top:top+side, left:left+side], (FACE_SIZE, FACE_SIZE), interpolation=cv2.INTER_CUBIC)
    for quality in (95, 90, 80, 70, 50):
        ok, jpeg = cv2.imencode('.jpg', crop, [cv2.IMWRITE_JPEG_QUALITY, quality])
        if ok and len(jpeg) <= MAX_BYTES:
            return jpeg.tobytes()
    raise ValueError('顔画像を1MB以下にできません')


LOG_EVERY = 1.0  # seconds between periodic [人検出] lines (events are printed at once)
_log = {'time': 0., 'confirmed': None}


def log_detection(people, captured, inference_ms):
    """Terminal line per second, plus one line when the confirmed person changes, so the run shows whether a person is found."""
    now = time.monotonic()
    confirmed = sorted({p['person_id'] for p in people if p.get('identity_state') == 'confirmed' and p.get('person_id')})
    if confirmed != _log['confirmed']:
        if confirmed:
            print(f'[人検出] 確定: {", ".join(confirmed)} を認識しました', flush=True)
        elif _log['confirmed']:
            print('[人検出] 確定していた人が見えなくなりました', flush=True)
        _log.update(confirmed=confirmed, time=now)
    if now - _log['time'] < LOG_EVERY:
        return
    _log['time'] = now
    unconfirmed = sum(1 for p in people if p.get('identity_state') != 'confirmed')
    if not people:
        text = '映っている人: 0人'
    else:
        text = f'映っている人: {len(people)}人 / 確定: {len(confirmed)}人' + (f'({", ".join(confirmed)})' if confirmed else '')
        if unconfirmed:
            text += f' / 顔を確認中: {unconfirmed}人'
    delay = now - captured
    print(f'[人検出] {text} / 検出の遅れ {delay:.2f}秒 / 推論 {inference_ms:.0f}ms', flush=True)


def add_face_endpoint(preview, detector, state):
    latest = {}
    detect = detector.PersonDetector.detect
    publish = state.FrameStore.publish_detection
    handler_for = preview.handler_for

    def keep_frame(self, frame):
        if 'frame' not in latest:
            print(f'[人検出] カメラ画像の演算を開始しました({frame.shape[1]}x{frame.shape[0]})', flush=True)
        latest['frame'] = frame
        return detect(self, frame)

    def keep_face(self, people, captured, stamp, *rest):
        publish(self, people, captured, stamp, *rest)  # same inference thread as keep_frame
        log_detection(people, captured, rest[0] if rest else 0.)
        latest['face'] = (latest['frame'], people, stamp, self.session_id)

    def with_face(store):
        class Handler(handler_for(store)):
            def head(self):
                """/head-status (JSON) and /head.jpg (the nearest face, confirmed or not) for stress_relay.py."""
                if self.headers.get('Host', '').split(':')[0] not in ('localhost', '127.0.0.1'):
                    return self.send_error(403)
                try:
                    frame, people, stamp, session = latest['face']
                    info, face = head_info(people, stamp, session)
                    if self.path == '/head-status':
                        body, mime = json.dumps(info).encode(), 'application/json'
                    elif face is None or not info['fresh']:
                        raise ValueError
                    else:
                        body, mime = face_jpeg(frame, face['face_bbox_xywh']), 'image/jpeg'
                except (KeyError, TypeError, ValueError):
                    return self.send_error(503, 'No face')
                self.send_response(200)
                for name, value in (('Content-Type', mime), ('Content-Length', str(len(body))), ('Cache-Control', 'no-store')):
                    self.send_header(name, value)
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                if self.path in ('/head-status', '/head.jpg'):
                    return self.head()
                if self.path != '/face.jpg':
                    return super().do_GET()
                if self.headers.get('Host', '').split(':')[0] not in ('localhost', '127.0.0.1'):
                    return self.send_error(403)
                try:
                    frame, people, stamp, session = latest['face']
                    face = nearest_face(people)  # bystanders do not block the evaluation
                    if time.time() - stamp > 2 or face is None:
                        raise ValueError
                    person = face['person_id']
                    body = face_jpeg(frame, face['face_bbox_xywh'])
                except (KeyError, TypeError, ValueError):
                    return self.send_error(503, 'No confirmed face')
                self.send_response(200)
                for name, value in (('Content-Type', 'image/jpeg'), ('Content-Length', str(len(body))),
                                    ('Cache-Control', 'no-store'), ('X-Stamp', repr(stamp)),
                                    ('X-Session', session), ('X-Person', person)):
                    self.send_header(name, value)
                self.end_headers()
                self.wfile.write(body)
        return Handler

    detector.PersonDetector.detect = keep_frame
    state.FrameStore.publish_detection = keep_face
    preview.handler_for = with_face


def main():
    directory = Path(sys.argv.pop(1)).resolve()
    sys.path.insert(0, str(directory))
    import recognition_settings

    # The prior single-person profile can hide a second person from the gate.
    configured = recognition_settings.SETTINGS
    recognition_settings.SETTINGS = replace(configured, max_people=3, confirm_hits=max(1, configured.confirm_hits))  # loosened for field test (H4)
    import detector
    import preview
    import state
    size = os.environ.get('MIRS_STRESS_CAPTURE')
    if size:
        width, height = map(int, size.split('x'))
        worker = preview.worker  # preview.main only accepts up to 1280x720
        preview.worker = lambda store, stop, device, *_: worker(store, stop, device, width, height)
        add_face_tracking(detector)  # before add_face_endpoint, which wraps detect again
        if os.environ.get('MIRS_SFACE_BACKEND') == 'onnxruntime':
            import face_identity
            import onnxruntime
            add_face_threads(face_identity, onnxruntime)
    add_face_endpoint(preview, detector, state)
    preview.main()


if __name__ == '__main__':
    main()
