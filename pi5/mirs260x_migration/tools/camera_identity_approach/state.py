"""Latest frame in RAM only; stale images never count as current detections."""
import threading
import time
import resource
import os
import uuid
from pathlib import Path
from identity import IdentitySession

STALE_SECONDS = 1.0


class FrameStore:
    def __init__(self):
        self.lock = threading.Lock()
        self.seq = 0
        self.session_id = uuid.uuid4().hex
        self.target_data = None
        self.target_captured = 0.
        self.jpeg = None
        self.captured = 0.
        self.memory_peak_mb = 0.
        self.identity=IdentitySession()
        self.data = {'state': 'starting', 'message': '検知モデルを準備しています', 'camera': None}

    def unavailable(self, state, message, camera=None):
        with self.lock:
            self.jpeg = None
            self.captured = 0.
            self.target_data = None
            self.data = dict(state=state, message=message, camera=camera)

    def publish(self, jpeg, people, *, captured, stamp, width, height, inference_ms, fps, camera,
                detection_age_s=None, detection_fps=0.):
        with self.lock:
            self.seq += 1
            self.jpeg = jpeg
            self.captured = captured
            self.data = dict(state='live', message='人物を検知しています', camera=camera,
                             people=people, width=width, height=height, captured_at=stamp,
                             detection_stamp=stamp-detection_age_s if detection_age_s is not None else None,
                             inference_ms=round(inference_ms, 1), fps=round(fps, 1),
                             detection_age_s=detection_age_s, detection_fps=round(detection_fps,1))

    def publish_detection(self,people,captured,stamp,inference_ms,fps):
        with self.lock:
            self.target_captured=captured
            self.target_data=dict(people=people,detection_stamp=stamp,inference_ms=inference_ms,detection_fps=fps)

    def invalidate_detection(self):
        with self.lock:self.target_data=None

    def target_snapshot(self,now=None):
        now=time.monotonic() if now is None else now
        with self.lock:
            result=dict(self.target_data or {})
            fresh=(self.target_data is not None and 0<=now-self.target_captured<=5.
                   and self.jpeg is not None and 0<=now-self.captured<=5.)  # loosened for field test (H4)
            if not fresh:result['people']=[]
            result.update(fresh=fresh,detection_fresh=fresh,frame_seq=self.seq,session_id=self.session_id,
                          detection_age_s=now-self.target_captured if self.target_data else None)
            result['identity']=self.identity.public(result.get('people',[]),fresh)
            result.update(state=self.data.get('state'),message=self.data.get('message'))  # why frames are missing
            return result

    def snapshot(self, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            result = dict(self.data)
            age = now-self.captured if self.captured else None
            fresh = self.jpeg is not None and age is not None and 0 <= age <= STALE_SECONDS
            result.update(frame_seq=self.seq, frame_age_s=age, fresh=fresh,
                          session_id=self.session_id,
                          mode='camera_identity_preview', motion_enabled=False, recording=False,
                          detector_name='MediaPipe Pose lite + Face + SFace',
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
            result['detection_fresh'] = fresh and detection_age is not None and 0 <= detection_age+(age or 0) <= 5.  # loosened (H4)
            if detection_age is not None:
                result['detection_age_s'] = detection_age+(age or 0)
                if not result['detection_fresh']:
                    result['people'] = []
            result['person_count'] = len(result.get('people', []))
            result['identity']=self.identity.public(result.get('people',[]),result['detection_fresh'])
            return result, self.jpeg if fresh else None

    def select_target(self,pid,seq):
        with self.lock:
            age=time.monotonic()-self.captured
            detection_age=self.data.get('detection_age_s')
            target_fresh=self.target_data is not None and 0<=time.monotonic()-self.target_captured<=5.  # loosened (H4)
            if self.jpeg is None or age>STALE_SECONDS or (not target_fresh and (detection_age is None or age+detection_age>5.)):
                raise ValueError('最新の顔識別結果を待ってから選択してください')
            if not isinstance(seq,int) or not self.seq-5<=seq<=self.seq:
                raise ValueError('画面を更新してから選び直してください')
            people=self.target_data['people'] if target_fresh else self.data.get('people',[])
            if not any(p.get('person_id')==pid and p.get('identity_state')=='confirmed' for p in people):
                raise ValueError('その人の顔を現在確認できません')
            self.identity.select(pid)
