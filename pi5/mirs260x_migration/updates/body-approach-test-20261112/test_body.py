import math,unittest
from types import SimpleNamespace as NS
from body_target import target_from_status

class BodyTests(unittest.TestCase):
    def setUp(self):
        self.config=NS(image_width=1280,image_height=720)
        self.data=dict(fresh=True,detection_fresh=True,detection_stamp=100.,session_id='session',
                       people=[dict(bbox_xyxy=[500,100,780,700],source_width=1280,source_height=720,
                                    face_bbox_xywh=None,head_yaw_deg=None,identity_state='unidentified')])
    def test_body_without_face_accepted(self):
        target=target_from_status(self.data,100.1,self.config)
        self.assertEqual(target.person_id,'BODY_TEST')
        self.assertEqual(target.bbox,(500,100,280,600))
    def test_stale_rejected(self):
        with self.assertRaises(ValueError):target_from_status(self.data,100.6,self.config)
    def test_multiple_rejected(self):
        self.data['people']*=2
        with self.assertRaises(ValueError):target_from_status(self.data,100.1,self.config)
    def test_no_body_rejected(self):
        self.data['people']=[]
        with self.assertRaises(ValueError):target_from_status(self.data,100.1,self.config)
    def test_face_only_path_rejected(self):
        self.data['people'][0]['range_box_source']='current_confirmed_face_envelope'
        with self.assertRaises(ValueError):target_from_status(self.data,100.1,self.config)
    def test_wrong_dimensions_rejected(self):
        self.data['people'][0]['source_width']=640
        with self.assertRaises(ValueError):target_from_status(self.data,100.1,self.config)
    def test_malformed_bbox_rejected(self):
        for box in [[0,0,math.nan,720],[-1,0,200,700],[500,200,400,700]]:
            self.data['people'][0]['bbox_xyxy']=box
            with self.assertRaises(ValueError):target_from_status(self.data,100.1,self.config)

if __name__=='__main__':unittest.main()
