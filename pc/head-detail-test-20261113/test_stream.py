import threading,time,unittest
from stream_delivery import LatestFrames

class StreamTests(unittest.TestCase):
    def test_slow_reader_gets_latest_only(self):
        frames=LatestFrames()
        for i in range(100):frames.publish(str(i).encode(),b'head')
        self.assertEqual(frames.next('full',1),(100,b'99'))
        self.assertEqual(len(frames.images),2)
    def test_channels_use_same_sequence(self):
        frames=LatestFrames();frames.publish(b'full',b'head')
        self.assertEqual(frames.next('full',0),(1,b'full'))
        self.assertEqual(frames.next('head',0),(1,b'head'))
    def test_no_duplicate_frames(self):
        frames=LatestFrames();frames.publish(b'full',b'head')
        self.assertIsNone(frames.next('full',1,.02))
    def test_stale_not_resent_or_busy_looped(self):
        frames=LatestFrames();frames.publish(b'full',b'head');frames.at=time.monotonic()-3
        began=time.monotonic();self.assertIsNone(frames.next('full',0,.03))
        self.assertGreaterEqual(time.monotonic()-began,.025)
    def test_waiting_client_wakes_on_new_image(self):
        frames=LatestFrames();received=[]
        thread=threading.Thread(target=lambda:received.append(frames.next('head',0,.5)));thread.start()
        frames.publish(b'full',b'head');thread.join(1)
        self.assertEqual(received,[(1,b'head')])

if __name__=='__main__':unittest.main()
