"""Start the existing preview with multi-person detection for this process only.

Adds GET /face.jpg: a square crop around the single confirmed face, taken from the
original capture frame (the stock /frame.jpg is 480px wide with boxes drawn on it).
"""
from dataclasses import replace
from pathlib import Path
import sys
import time

FACE_SIZE = 720        # fixed output so the estimator sees a constant image size
FACE_SCALE = 2.2       # crop side / face size
MAX_BYTES = 1_000_000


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


def add_face_endpoint(preview, detector, state):
    latest = {}
    detect = detector.PersonDetector.detect
    publish = state.FrameStore.publish_detection
    handler_for = preview.handler_for

    def keep_frame(self, frame):
        latest['frame'] = frame
        return detect(self, frame)

    def keep_face(self, people, captured, stamp, *rest):
        publish(self, people, captured, stamp, *rest)  # same inference thread as keep_frame
        latest['face'] = (latest['frame'], people, stamp, self.session_id)

    def with_face(store):
        class Handler(handler_for(store)):
            def do_GET(self):
                if self.path != '/face.jpg':
                    return super().do_GET()
                if self.headers.get('Host', '').split(':')[0] not in ('localhost', '127.0.0.1'):
                    return self.send_error(403)
                try:
                    frame, people, stamp, session = latest['face']
                    if time.time() - stamp > 2 or len(people) != 1 or people[0].get('identity_state') != 'confirmed':
                        raise ValueError
                    person = people[0]['person_id']
                    body = face_jpeg(frame, people[0]['face_bbox_xywh'])
                except (KeyError, TypeError, ValueError):
                    return self.send_error(503, 'No single confirmed face')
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
    recognition_settings.SETTINGS = replace(configured, max_people=3, confirm_hits=max(2, configured.confirm_hits))
    import detector
    import preview
    import state
    add_face_endpoint(preview, detector, state)
    preview.main()


if __name__ == '__main__':
    main()
