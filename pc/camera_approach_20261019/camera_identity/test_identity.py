"""Identity invariants with artificial vectors; no camera/biometrics/files."""
import unittest
import threading
import json
import time
from unittest.mock import patch
from http.server import ThreadingHTTPServer
from urllib.request import Request,urlopen
from urllib.error import HTTPError
import numpy as np
from identity import IdentitySession
from state import FrameStore
from preview import handler_for,capture_loop


def feature(index):
    v=np.zeros(128,np.float32);v[index]=1.;return v


class IdentityTests(unittest.TestCase):
    def enroll(self,session,v,start=0.):
        for t in [start,start+.2,start+.4]:result=session.update([v],t)[0]
        self.assertEqual(result['identity_state'],'confirmed')
        return result['person_id']

    def test_enrollment_requires_three_consistent_frames(self):
        s=IdentitySession();v=feature(0)
        self.assertIsNone(s.update([v],0)[0]['person_id'])
        self.assertIsNone(s.update([v],.2)[0]['person_id'])
        self.assertEqual(s.update([v],.4)[0]['person_id'],'P01')

    def test_order_crossing_keeps_face_ids(self):
        s=IdentitySession();a,b=feature(0),feature(1)
        for t in [0,.2,.4]:result=s.update([a,b],t)
        ids=[p['person_id'] for p in result];self.assertEqual(ids,['P01','P02'])
        result=s.update([b,a],.6)
        self.assertEqual([p['person_id'] for p in result],ids[::-1])

    def test_disappearance_does_not_switch_selected_target(self):
        s=IdentitySession();a,b=feature(0),feature(1);pid=self.enroll(s,a)
        s.select(pid)
        for t in [.6,.8,1.0]:other=s.update([b],t)
        self.assertNotEqual(other[0]['person_id'],pid)
        self.assertEqual(s.public(other,True)['state'],'waiting')
        self.assertEqual(s.public(other,True)['selected_id'],pid)
        self.assertIsNone(s.update([a],2)[0]['person_id'])
        returned=s.update([a],2.2)
        self.assertEqual(returned[0]['person_id'],pid)
        self.assertEqual(s.public(returned,True)['state'],'visible')

    def test_duplicate_face_matches_are_ambiguous(self):
        s=IdentitySession();a=feature(0);self.enroll(s,a)
        people=s.update([a,a],.6)
        self.assertTrue(all(p['identity_state']=='ambiguous' and p['person_id'] is None for p in people))

    def test_missing_bad_and_uncertain_features_cannot_be_confirmed(self):
        s=IdentitySession();pid=self.enroll(s,feature(0));s.select(pid)
        for v in [None,np.zeros(128),np.full(128,np.nan),np.ones(64),.4*feature(0)+np.sqrt(.84)*feature(1)]:
            people=s.update([v],1)
            self.assertIsNone(people[0]['person_id']);self.assertEqual(s.public(people,True)['state'],'waiting')

    def test_fixed_reference_is_not_adapted_to_a_different_person(self):
        s=IdentitySession();pid=self.enroll(s,feature(0));ref=s.references[pid].copy()
        for t in range(1,10):s.update([feature(0)+.2*feature(1)],t)
        np.testing.assert_array_equal(s.references[pid],ref)

    def test_stale_view_and_release(self):
        s=IdentitySession();pid=self.enroll(s,feature(0));s.select(pid)
        p=[dict(person_id=pid,identity_state='confirmed')]
        self.assertEqual(s.public(p,False)['state'],'waiting')
        s.release();self.assertEqual(s.public(p,True)['state'],'unselected')

    def test_references_bounded_and_unselected_by_default(self):
        s=IdentitySession()
        for i in range(20):self.enroll(s,feature(i),i) if i<16 else [s.update([feature(i)],i+j*.2) for j in range(3)]
        self.assertEqual(len(s.references),16);self.assertIsNone(s.selected_id)


class ControlTests(unittest.TestCase):
    def test_motion_metadata_updates_without_waiting_for_video_capture(self):
        store=FrameStore();now=time.monotonic()
        store.publish(b'jpeg',[],captured=now,stamp=100.,width=480,height=270,inference_ms=100,fps=5,
                      camera='test',detection_age_s=.3)
        store.publish_detection([dict(person_id='P01',identity_state='confirmed')],now,100.,100.,5.)
        target=store.target_snapshot(now+.1)
        self.assertTrue(target['detection_fresh']);self.assertEqual(len(target['people']),1)
        self.assertEqual(store.snapshot(now+.1)[0]['people'],[])
        self.assertEqual(target['detection_stamp'],100.)
        self.assertFalse(store.target_snapshot(now+.51)['detection_fresh'])
        store.invalidate_detection();self.assertFalse(store.target_snapshot(now+.1)['detection_fresh'])

    def test_measurement_capture_time_never_refreshes_when_read(self):
        store=FrameStore();now=time.monotonic()
        store.publish(b'jpeg',[],captured=now,stamp=100.,width=480,height=360,inference_ms=100,fps=5,
                      camera='test',detection_age_s=.2)
        a=store.snapshot(now=now)[0];b=store.snapshot(now=now+.4)[0]
        self.assertAlmostEqual(a['detection_stamp'],99.8)
        self.assertEqual(a['detection_stamp'],b['detection_stamp'])
        self.assertTrue(a['detection_fresh']);self.assertFalse(b['detection_fresh'])
        self.assertEqual(a['session_id'],b['session_id'])

    def test_person_overlay_keeps_camera_device_metadata(self):
        store=FrameStore();stop=threading.Event();device='/dev/v4l/by-id/test-video-index0'
        class Capture:
            def isOpened(self):return True
            def set(self,*args):pass
            def read(self):stop.set();return True,np.zeros((480,640,3),np.uint8)
            def release(self):pass
        class Pipeline:
            def submit(self,*args):pass
            def reset(self):pass
            def snapshot(self,now):return [dict(bbox_xyxy=[10,10,100,200],label='test')],.1,100.,5.
        with patch('preview.usb_cameras',return_value=[device]),patch('preview.cv2.VideoCapture',return_value=Capture()):
            capture_loop(store,stop,Pipeline(),None)
        self.assertEqual(store.snapshot()[0]['camera'],device)

    def test_select_requires_a_current_confirmed_face_and_same_origin(self):
        store=FrameStore();v=feature(0)
        for t in [0,.2,.4]:person=store.identity.update([v],t)[0]
        now=time.monotonic()
        store.publish(b'jpeg',[person],captured=now,stamp=time.time(),width=480,height=360,inference_ms=100,fps=5,camera='test',detection_age_s=0,detection_fps=5)
        server=ThreadingHTTPServer(('127.0.0.1',0),handler_for(store));server.daemon_threads=True
        thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start();base=f'http://127.0.0.1:{server.server_port}'
        def post(data,origin):
            return urlopen(Request(base+'/target',data=json.dumps(data).encode(),headers={'Content-Type':'application/json','Origin':origin}),timeout=2)
        try:
            select=dict(action='select',person_id='P01',frame_seq=1)
            with self.assertRaises(HTTPError) as e:post(select,'http://other.example')
            self.assertEqual(e.exception.code,403)
            with post(select,base) as response:self.assertTrue(json.load(response)['ok'])
            self.assertEqual(store.identity.selected_id,'P01')
            store.unavailable('no_camera','camera disconnected')
            with self.assertRaises(HTTPError) as e:post(select,base)
            self.assertEqual(e.exception.code,409)
            with post(dict(action='release'),base) as response:self.assertTrue(json.load(response)['ok'])
            self.assertIsNone(store.identity.selected_id)
        finally:server.shutdown();server.server_close();thread.join(2)


if __name__=='__main__':unittest.main(verbosity=2)
