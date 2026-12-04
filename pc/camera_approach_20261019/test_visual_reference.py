from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
sys.path.append(str(Path(__file__).resolve().parent.parent/'person_approach'))
from person_approach.person_target import CameraTarget,Configuration
from person_approach.synthetic_scene import camera_packet
from visual_range import VisualTarget


class Tests(unittest.TestCase):
    def setUp(self):self.config=Configuration(camera_x_m=.255);self.target=VisualTarget(self.config)
    def frame(self,t,**kw):return CameraTarget.parse(camera_packet(t,self.config,person=(1.5,0.),**kw))
    def reference(self):
        for i in range(7):result=self.target.reference(self.frame(100+i*.2),100+i*.2)
        self.assertTrue(result)
    def test_reference_requires_distinct_fresh_frames(self):
        camera=self.frame(100.)
        for i in range(4):self.assertFalse(self.target.reference(camera,100.+i*.1))
    def test_same_person_and_camera_session_required(self):
        self.reference()
        for key,value in [('person_id','other'),('source','restarted'),('detected',False),('identity_confirmed',False)]:
            with self.assertRaises(ValueError):self.target.command(self.frame(101.4,**{key:value}),101.4)
    def test_stale_and_large_head_turn_stop(self):
        self.reference()
        with self.assertRaises(ValueError):self.target.command(self.frame(101.4),102.)
        with self.assertRaises(ValueError):self.target.command(self.frame(101.4,head_yaw_deg=40.),101.4)
    def test_reference_rejects_moving_person(self):
        for i in range(6):
            camera=self.frame(100+i*.2,bbox=[300,80,40+i*3,60])
            if i==5:
                with self.assertRaises(ValueError):self.target.reference(camera,101.)
            else:self.target.reference(camera,100+i*.2)

if __name__=='__main__':unittest.main(verbosity=2)
