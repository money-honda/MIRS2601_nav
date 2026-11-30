import unittest
from types import SimpleNamespace as NS
from gaze_target import target_from_status,reference_range

class GazeTests(unittest.TestCase):
    def setUp(self):
        self.config=NS(image_width=1280,image_height=720)
        self.data=dict(fresh=True,capture_stamp=100.,session_id='camera',face_detected=True,
                       facing_robot=True,yaw_deg=0.,pitch_deg=0.,native_width=3840,native_height=2160,
                       head_box=[1800,600,2100,900])
    def test_facing_without_identity_accepted(self):
        t=target_from_status(self.data,100.1,self.config)
        self.assertEqual(t.bbox,(600,200,100,100))
    def test_brief_oblique_observation_accepted(self):
        self.data.update(yaw_deg=44,pitch_deg=49)
        target_from_status(self.data,101.1,self.config)
    def test_camera_reference_uses_lidar_origin(self):
        c=NS(cx_px=640,fx_px=914,camera_yaw_deg=0,camera_x_m=.255,camera_y_m=-.005)
        t=NS(bbox=(600,200,80,80))
        self.assertAlmostEqual(reference_range(t,c,1.5),(1.755**2+.005**2)**.5)
    def test_not_facing_rejected(self):
        for k,v in [('facing_robot',False),('face_detected',False),('yaw_deg',50),('pitch_deg',60)]:
            d=dict(self.data);d[k]=v
            with self.assertRaises(ValueError):target_from_status(d,100.1,self.config)
    def test_stale_rejected(self):
        with self.assertRaises(ValueError):target_from_status(self.data,101.3,self.config)
    def test_wrong_aspect_rejected(self):
        self.data['native_height']=1500
        with self.assertRaises(ValueError):target_from_status(self.data,100.1,self.config)
    def test_invalid_box_rejected(self):
        self.data['head_box']=[0,0,float('nan'),100]
        with self.assertRaises(ValueError):target_from_status(self.data,100.1,self.config)

if __name__=='__main__':unittest.main()
