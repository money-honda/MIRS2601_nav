import math,unittest
from types import SimpleNamespace as NS
from gaze_acquisition import acquire
from gaze_surface_track import SurfaceTrack

class AcquisitionTests(unittest.TestCase):
    def setUp(self):
        self.config=NS(image_width=1280,cx_px=640,fx_px=914,camera_x_m=.255,camera_y_m=0,camera_yaw_deg=0)
        self.box=[600,200,680,400]
    def points(self,r):return [(r*math.cos(a),r*math.sin(a)) for a in (-.02,-.01,0,.01,.02)]
    def test_near_person(self):self.assertAlmostEqual(acquire(self.points(1.8),self.config,self.box)['distance_m'],1.8)
    def test_five_metres_from_camera(self):
        d=acquire(self.points(5.2),self.config,self.box)
        self.assertGreater(d['distance_m'],5)
        t=SurfaceTrack('test','GAZE_TEST',100.,d['distance_m'],d['bearing_rad'])
        self.assertEqual(t.update(self.points(5.2),100.,100.)['frames'],1)
    def test_beyond_five_metres_rejected(self):
        with self.assertRaises(ValueError):acquire(self.points(5.4),self.config,self.box)
    def test_multiple_valid_depths_rejected(self):
        with self.assertRaises(ValueError):acquire(self.points(1.5)+self.points(4.5),self.config,self.box)
    def test_isolated_noise_ignored(self):
        d=acquire(self.points(4.8)+[(2.,0.)],self.config,self.box)
        self.assertAlmostEqual(d['distance_m'],4.8)
    def test_foreground_cluster_at_roi_edge_rejected(self):
        ray=math.atan2(640-730,914)
        edge=[(.255+3.5*math.cos(ray+a),3.5*math.sin(ray+a)) for a in (-.002,-.001,0,.001,.002)]
        d=acquire(edge+self.points(5.2),self.config,self.box)
        self.assertAlmostEqual(d['distance_m'],5.2)
    def test_too_few_points_rejected(self):
        with self.assertRaises(ValueError):acquire([(4.,0.),(4.,.01)],self.config,self.box)
    def test_side_points_rejected(self):
        with self.assertRaises(ValueError):acquire([(1.,3.),(1.01,3.),(1.02,3.)],self.config,self.box)

if __name__=='__main__':unittest.main()
