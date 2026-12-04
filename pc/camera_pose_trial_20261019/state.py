"""Latest frame in RAM only; stale images never count as current detections."""
import threading
import time
import resource
import os
from pathlib import Path

STALE_SECONDS = 1.0


class FrameStore:
    def __init__(self):
        self.lock = threading.Lock()
        self.seq = 0
        self.jpeg = None
        self.captured = 0.
        self.memory_peak_mb = 0.
        self.data = {'state': 'starting', 'message': '検知モデルを準備しています', 'camera': None}

    def unavailable(self, state, message, camera=None):
        with self.lock:
            self.jpeg = None
            self.captured = 0.
            self.data = dict(state=state, message=message, camera=camera)

    def publish(self, jpeg, people, *, captured, stamp, width, height, inference_ms, fps, camera,
                detection_age_s=None, detection_fps=0.):
        with self.lock:
            self.seq += 1
            self.jpeg = jpeg
            self.captured = captured
            self.data = dict(state='live', message='人物を検知しています', camera=camera,
                             people=people, width=width, height=height, captured_at=stamp,
                             inference_ms=round(inference_ms, 1), fps=round(fps, 1),
                             detection_age_s=detection_age_s, detection_fps=round(detection_fps,1))

    def snapshot(self, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            result = dict(self.data)
            age = now-self.captured if self.captured else None
            fresh = self.jpeg is not None and age is not None and 0 <= age <= STALE_SECONDS
            result.update(frame_seq=self.seq, frame_age_s=age, fresh=fresh,
                          mode='supplied_pose_face_trial', motion_enabled=False, recording=False,
                          detector_name='MediaPipe Pose lite + Face (provided file)',
                          memory_peak_mb=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024,1))
            try:
                result['memory_rss_mb']=round(int(Path('/proc/self/statm').read_text().split()[1])*os.sysconf('SC_PAGE_SIZE')/1048576,1)
            except (OSError,ValueError,IndexError):
                result['memory_rss_mb']=None
            self.memory_peak_mb=max(self.memory_peak_mb,result['memory_peak_mb'],result['memory_rss_mb'] or 0.)
            result['memory_peak_mb']=self.memory_peak_mb
            if not fresh:
                result['people'] = []
                if result['state'] == 'live':
                    result.update(state='stale', message='映像の更新が途切れました。再接続を待っています')
            detection_age = result.get('detection_age_s')
            result['detection_fresh'] = fresh and detection_age is not None and 0 <= detection_age+(age or 0) <= .5
            if detection_age is not None:
                result['detection_age_s'] = detection_age+(age or 0)
                if not result['detection_fresh']:
                    result['people'] = []
            result['person_count'] = len(result.get('people', []))
            return result, self.jpeg if fresh else None
