"""Public-image/model and stale-state integration checks; never opens USB cameras."""
import json
import struct
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen
from http.server import ThreadingHTTPServer
import cv2
import numpy as np
from detector import PersonDetector, letterbox, restore
from state import FrameStore
from preview import handler_for, worker
from pipeline import LatestDetection

ROOT = Path(__file__).resolve().parent
EVIDENCE = {}


class ModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.detector = PersonDetector()

    def test_public_people_image_detects_person(self):
        image = cv2.imread(str(ROOT/'assets/test-basketball.png'))
        self.assertIsNotNone(image)
        start=time.monotonic();people=self.detector.detect(image)
        EVIDENCE.update(public_image_people=len(people), public_image_inference_ms=(time.monotonic()-start)*1000)
        self.assertGreaterEqual(len(people),1)
        h,w=image.shape[:2]
        for person in people:
            x1,y1,x2,y2=person['bbox_xyxy']
            self.assertTrue(0<=x1<x2<=w and 0<=y1<y2<=h)
            self.assertGreaterEqual(person['confidence'],.45)

    def test_black_image_has_no_people(self):
        self.assertEqual(self.detector.detect(np.zeros((480,640,3),dtype=np.uint8)),[])

    def test_letterbox_returns_correct_original_bounds(self):
        image=np.zeros((360,640,3),dtype=np.uint8)
        result,t=letterbox(image)
        self.assertEqual(result.shape,(416,416,3))
        left,top,sx,sy=t
        self.assertEqual(restore([left,top,left+640*sx,top+360*sy],t,image.shape),[0,0,640,360])


class StateTests(unittest.TestCase):
    def frame(self,store):
        now=time.monotonic()
        store.publish(b'jpeg', [{'bbox_xyxy':[1,1,10,20],'confidence':.9}], captured=now,
                      stamp=time.time(),width=640,height=480,inference_ms=30,fps=5,camera='/dev/video0')
        return now

    def test_old_frames_clear_image_and_person_count(self):
        store=FrameStore();now=self.frame(store)
        status,jpeg=store.snapshot(now+.2)
        self.assertTrue(status['fresh']);self.assertEqual(status['person_count'],1)
        status,jpeg=store.snapshot(now+1.01)
        self.assertEqual(status['state'],'stale');self.assertIsNone(jpeg);self.assertEqual(status['people'],[])
        self.assertFalse(status['motion_enabled']);self.assertFalse(status['recording'])

    def test_disconnect_invalidates_previous_frame(self):
        store=FrameStore();self.frame(store);store.unavailable('no_camera','カメラ未接続')
        status,jpeg=store.snapshot();self.assertFalse(status['fresh']);self.assertEqual(status['person_count'],0);self.assertIsNone(jpeg)

    def test_fresh_video_does_not_keep_expired_detection(self):
        store=FrameStore();now=time.monotonic()
        store.publish(b'jpeg',[{'bbox_xyxy':[1,1,10,20],'confidence':.9}],captured=now,
                      stamp=time.time(),width=480,height=360,inference_ms=100,fps=15,camera='/dev/video0',
                      detection_age_s=.4,detection_fps=8)
        status,jpeg=store.snapshot(now+.2)
        self.assertTrue(status['fresh']);self.assertFalse(status['detection_fresh'])
        self.assertEqual(status['person_count'],0);self.assertEqual(jpeg,b'jpeg')

    def test_stream_packets_pair_image_with_metadata_and_report_disconnect(self):
        store=FrameStore();self.frame(store)
        server=ThreadingHTTPServer(('127.0.0.1',0),handler_for(store))
        server.daemon_threads=True
        thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
        try:
            with urlopen(f'http://127.0.0.1:{server.server_port}/stream',timeout=2) as response:
                self.assertGreater(float(response.headers['X-Server-Time']),0)
                def packet():
                    meta_length,image_length=struct.unpack('!II',response.read(8))
                    return json.loads(response.read(meta_length)),response.read(image_length)
                status,jpeg=packet();self.assertTrue(status['fresh']);self.assertEqual(jpeg,b'jpeg')
                store.unavailable('no_camera','カメラ未接続')
                status,jpeg=packet();self.assertFalse(status['fresh']);self.assertEqual(jpeg,b'')
        finally:server.shutdown();server.server_close();thread.join(2)

    def test_missing_usb_does_not_open_internal_video_devices(self):
        store=FrameStore()
        class Once:
            done=False
            def is_set(self):return self.done
            def wait(self,seconds):self.done=True
        with patch('preview.PersonDetector'),patch('preview.usb_cameras',return_value=[]),patch('preview.cv2.VideoCapture') as capture:
            worker(store,Once());capture.assert_not_called()
        self.assertEqual(store.snapshot()[0]['state'],'no_camera')

    def test_http_requires_fresh_image_and_local_host(self):
        store=FrameStore()
        server=ThreadingHTTPServer(('127.0.0.1',0),handler_for(store));thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
        base=f'http://127.0.0.1:{server.server_port}'
        try:
            with urlopen(base+'/status',timeout=2) as response:self.assertFalse(json.load(response)['fresh'])
            with self.assertRaises(HTTPError) as error:urlopen(base+'/frame.jpg',timeout=2)
            self.assertEqual(error.exception.code,503)
            self.frame(store)
            with urlopen(base+'/frame.jpg',timeout=2) as response:self.assertEqual(response.read(),b'jpeg')
            with self.assertRaises(HTTPError) as error:urlopen(Request(base+'/status',headers={'Host':'other.example'}),timeout=2)
            self.assertEqual(error.exception.code,403)
            with self.assertRaises(HTTPError) as error:urlopen(base+'/../../README.md',timeout=2)
            self.assertEqual(error.exception.code,404)
        finally:server.shutdown();server.server_close();thread.join(2)


class PipelineTests(unittest.TestCase):
    def test_slow_inference_drops_backlog_and_old_camera_results(self):
        pipeline=LatestDetection();entered=threading.Event();release=threading.Event();calls=[]
        class Slow:
            def detect(self,frame):
                calls.append(frame)
                if frame==1:entered.set();release.wait(2)
                return [{'frame':frame}]
        errors=[]
        thread=threading.Thread(target=pipeline.run,args=(Slow(),errors.append));thread.start()
        try:
            now=time.monotonic();pipeline.submit(1,now);self.assertTrue(entered.wait(1))
            pipeline.submit(2,now);pipeline.reset()
            pipeline.submit(3,now);pipeline.submit(4,now);release.set()
            deadline=time.monotonic()+1
            while time.monotonic()<deadline and pipeline.snapshot()[0]!=[{'frame':4}]:time.sleep(.005)
            self.assertEqual(calls,[1,4]);self.assertEqual(pipeline.snapshot()[0],[{'frame':4}])
            self.assertEqual(pipeline.snapshot(now+1)[0],[]);self.assertEqual(errors,[])
            pipeline.reset();self.assertEqual(pipeline.snapshot()[0],[])
        finally:release.set();pipeline.close();thread.join(2)

    def test_reset_rejects_an_inflight_result(self):
        pipeline=LatestDetection();entered=threading.Event();release=threading.Event();completed=threading.Event()
        class Slow:
            def detect(self,frame):entered.set();release.wait(2);completed.set();return [{'person':1}]
        thread=threading.Thread(target=pipeline.run,args=(Slow(),lambda error:None));thread.start()
        try:
            pipeline.submit(1,time.monotonic());self.assertTrue(entered.wait(1));pipeline.reset();release.set()
            self.assertTrue(completed.wait(1));pipeline.close();thread.join(2)
            self.assertEqual(pipeline.snapshot()[0],[])
        finally:release.set();pipeline.close();thread.join(2)


if __name__=='__main__':
    suite=unittest.defaultTestLoader.loadTestsFromModule(__import__(__name__))
    result=unittest.TextTestRunner(verbosity=2).run(suite)
    evidence=dict(passed=result.wasSuccessful(),tests=result.testsRun,opencv=cv2.__version__,
                  camera_tested=False,motion_enabled=False,**EVIDENCE)
    (ROOT/'test-result.json').write_text(json.dumps(evidence,indent=2))
    raise SystemExit(0 if result.wasSuccessful() else 1)
