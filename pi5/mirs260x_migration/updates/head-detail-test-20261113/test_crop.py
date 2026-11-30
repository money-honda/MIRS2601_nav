import math,unittest
from types import SimpleNamespace as P
from crop_geometry import around,head_box

class CropTests(unittest.TestCase):
    def test_native_crop_not_preview_coordinates(self):
        self.assertEqual(around(.5,.5,1920,1080,.1),(864,444,1056,636))
    def test_edges_clipped(self):
        for u,v in [(0,0),(1,1)]:
            x0,y0,x1,y1=around(u,v,1920,1080,.2)
            self.assertTrue(0<=x0<x1<=1920 and 0<=y0<y1<=1080)
    def test_invalid_rejected(self):
        for u,v,f in [(math.nan,.5,.1),(2,.5,.1),(.5,.5,.001)]:
            with self.assertRaises(ValueError):around(u,v,1920,1080,f)
    def test_pose_without_head_has_no_crop(self):
        self.assertIsNone(head_box([P(x=.5,y=.4,visibility=.1)]*11,1920,1080))
    def test_visible_head_crops_original(self):
        box=head_box([P(x=.48+i*.004,y=.3,visibility=.8) for i in range(11)],1920,1080)
        self.assertIsNotNone(box);self.assertGreater(box[2]-box[0],100)

if __name__=='__main__':unittest.main()
