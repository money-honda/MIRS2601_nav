import threading
import time
import unittest
from pipeline import LatestDetection


class Tests(unittest.TestCase):
    def test_completed_detection_is_delivered_without_another_camera_frame(self):
        pipe=LatestDetection();done=threading.Event();received=[]
        class Detector:
            def detect(self,frame):return [{'person_id':'P01'}]
        def deliver(*args):received.append(args);done.set()
        thread=threading.Thread(target=pipe.run,args=(Detector(),lambda e:None,deliver));thread.start()
        captured=time.monotonic()
        try:
            pipe.submit(object(),captured,123.)
            self.assertTrue(done.wait(2))
            self.assertEqual(received[0][1:3],(captured,123.))
            self.assertEqual(received[0][0],[{'person_id':'P01'}])
        finally:pipe.close();thread.join(2)

    def test_camera_reset_rejects_inflight_old_session_result(self):
        pipe=LatestDetection();entered=threading.Event();release=threading.Event();published=threading.Event()
        class Detector:
            def detect(self,frame):entered.set();release.wait(2);return [{'person_id':'old'}]
        thread=threading.Thread(target=pipe.run,args=(Detector(),lambda e:None,lambda *a:published.set()));thread.start()
        try:
            pipe.submit(object(),time.monotonic(),123.)
            self.assertTrue(entered.wait(2));pipe.reset();release.set()
            self.assertFalse(published.wait(.1));self.assertIsNone(pipe.result)
        finally:release.set();pipe.close();thread.join(2)

if __name__=='__main__':unittest.main(verbosity=2)
