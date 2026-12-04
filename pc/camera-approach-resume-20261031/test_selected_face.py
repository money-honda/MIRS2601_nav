"""Fresh SFace validation is required on every selected-face tracking result."""
import math,time,sys,unittest
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import patch,Mock
import numpy as np
ROOT=Path(__file__).resolve().parent
sys.path[:0]=[str(ROOT/'candidate/tools/camera_identity_approach'),
             str(ROOT/'before/tools/camera_identity_approach')]
from detector import PersonDetector
from face_tracking import search_roi,range_box

class Tests(unittest.TestCase):
    def detector(self):
        n=PersonDetector.__new__(PersonDetector);n.fast_selected=True;n.hfov=70.
        n.last_face=('P01',[590.,290.,100.,120.],time.monotonic());n.last_boxes={}
        n.identity=S(public=lambda *args:{'selected_id':'P01'},update=Mock(return_value=[{'person_id':'P01','identity_state':'confirmed'}]))
        n.face=S(records=[],matrices=[],detect=Mock(return_value=S(face_landmarks=[[object()]],facial_transformation_matrixes=[np.eye(4)])))
        n.features=S(extract=Mock(return_value=np.ones(128)),quality={'reason':'accepted'})
        n.detect_frame=Mock(side_effect=AssertionError('Full-body detection must not run during a confirmed fast frame'))
        return n
    def run_frame(self,n):
        with patch('detector.face_row',return_value=np.array([600.,300.,100.,120.]+[0.]*11)):
            return n.detect(np.zeros((720,1280,3),np.uint8))
    def test_new_face_features_are_verified_for_each_frame(self):
        n=self.detector()
        for _ in range(2):
            result=self.run_frame(n);self.assertEqual(result[0]['person_id'],'P01')
            self.assertEqual(result[0]['range_box_source'],'current_confirmed_face_envelope')
            self.assertIsNone(result[0]['body_yaw_deg'])
        self.assertEqual(n.features.extract.call_count,2);self.assertEqual(n.identity.update.call_count,2)
        self.assertEqual(n.face.records,[]);n.detect_frame.assert_not_called()
    def test_different_or_unconfirmed_identity_publishes_loss(self):
        for result in ({'person_id':'P02','identity_state':'confirmed'},
                       {'person_id':'P01','identity_state':'unconfirmed'},
                       {'person_id':None,'identity_state':'unknown'}):
            with self.subTest(result=result):
                n=self.detector();n.identity.update.return_value=[result]
                self.assertEqual(self.run_frame(n),[]);self.assertIsNone(n.last_face)
                n.detect_frame.assert_not_called()
    def test_face_loss_does_not_reuse_previous_position(self):
        n=self.detector();n.face.detect.return_value=S(face_landmarks=[],facial_transformation_matrixes=[])
        self.assertEqual(self.run_frame(n),[]);self.assertIsNone(n.last_face)
        n.features.extract.assert_not_called();n.identity.update.assert_not_called()
    def test_expired_tracking_returns_to_full_search(self):
        n=self.detector();n.last_face=('P01',[590,290,100,120],time.monotonic()-1.)
        n.detect_frame=Mock(return_value=[])
        self.assertEqual(self.run_frame(n),[]);n.detect_frame.assert_called_once();n.face.detect.assert_not_called()
    def test_roi_bounds_and_invalid_geometry(self):
        for box in ([0,0,100,120],[1200,650,70,70],[590,290,100,120]):
            x0,y0,x1,y1=search_roi(box,1280,720)
            self.assertTrue(0<=x0<x1<=1280 and 0<=y0<y1<=720)
            x0,y0,x1,y1=range_box(box,1280,720)
            self.assertTrue(0<=x0<x1<=1280 and 0<=y0<y1<=720)
        for box in ([0,0,0,10],[math.nan,0,20,20],[2000,2000,10,10]):
            with self.assertRaises(ValueError):search_roi(box,1280,720)

if __name__=='__main__':unittest.main(verbosity=2)
