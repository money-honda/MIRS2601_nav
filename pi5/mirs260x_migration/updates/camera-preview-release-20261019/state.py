"""Latest frame in RAM only; stale images never count as current detections."""
import threading
import time

STALE_SECONDS = 1.0


class FrameStore:
    def __init__(self):
        self.lock = threading.Lock()
        self.seq = 0
        self.jpeg = None
        self.captured = 0.
        self.data = {'state': 'starting', 'message': '検知モデルを準備しています', 'camera': None}

    def unavailable(self, state, message, camera=None):
        with self.lock:
            self.jpeg = None
            self.captured = 0.
            self.data = dict(state=state, message=message, camera=camera)

    def publish(self, jpeg, people, *, captured, stamp, width, height, inference_ms, fps, camera):
        with self.lock:
            self.seq += 1
            self.jpeg = jpeg
            self.captured = captured
            self.data = dict(state='live', message='人物を検知しています', camera=camera,
                             people=people, width=width, height=height, captured_at=stamp,
                             inference_ms=round(inference_ms, 1), fps=round(fps, 1))

    def snapshot(self, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            result = dict(self.data)
            age = now-self.captured if self.captured else None
            fresh = self.jpeg is not None and age is not None and 0 <= age <= STALE_SECONDS
            result.update(frame_seq=self.seq, frame_age_s=age, fresh=fresh,
                          mode='camera_detection_only', motion_enabled=False, recording=False)
            if not fresh:
                result['people'] = []
                if result['state'] == 'live':
                    result.update(state='stale', message='映像の更新が途切れました。再接続を待っています')
            result['person_count'] = len(result.get('people', []))
            return result, self.jpeg if fresh else None
