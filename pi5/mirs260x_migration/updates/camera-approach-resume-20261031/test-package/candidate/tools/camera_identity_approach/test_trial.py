"""Unmodified supplied algorithm + real models; public/blank images only."""
import hashlib
import json
import math
from pathlib import Path
import resource
import time
import unittest
import cv2
import numpy as np
import person_detect as original
from detector import PersonDetector

ROOT=Path(__file__).resolve().parent
EVIDENCE={}


class SuppliedFunctions(unittest.TestCase):
    def test_original_attachment_unchanged(self):
        self.assertEqual(hashlib.sha256((ROOT/'person_detect.py').read_bytes()).hexdigest(),
                         '1b9bb34ad6c1dd21e9aac7a553334e2dbb1e3aad90670bdcd4ddca0e9ac0c2e5')

    def test_camera_centre_ray(self):
        np.testing.assert_allclose(original.pixel_to_ray(320,240,640,480,70),[0,0,1])
        ray=original.pixel_to_ray(640,240,640,480,70)
        self.assertAlmostEqual(original.ray_angles(ray)[0],35)
        self.assertAlmostEqual(np.linalg.norm(ray),1)

    def test_padded_bgr_image_conversion(self):
        data=bytes([1,2,3,4,5,6,0,0,7,8,9,10,11,12,0,0])
        rgb=original.image_to_rgb(data,2,2,8,'bgr8')
        self.assertEqual(rgb.tolist(),[[[3,2,1],[6,5,4]],[[9,8,7],[12,11,10]]])
        self.assertTrue(rgb.flags.c_contiguous)

    def test_body_direction_and_visibility(self):
        vis=np.ones(33);world=np.zeros((33,3));world[11,0]=world[23,0]=.2
        world[12,0]=world[24,0]=-.2
        self.assertEqual(original.yaw_label(original.body_yaw(vis,world,.5)),'front')
        vis[11]=0;self.assertIsNone(original.body_yaw(vis,world,.5))
        self.assertEqual(original.yaw_label(90),'right');self.assertEqual(original.yaw_label(-90),'left')

    def test_yaw_quaternion_normalized(self):
        self.assertAlmostEqual(sum(v*v for v in original.yaw_quat(70)),1)


class RealModels(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.detector=PersonDetector()
    @classmethod
    def tearDownClass(cls):cls.detector.close()

    def test_blank_no_person(self):
        self.assertEqual(self.detector.detect(np.zeros((480,640,3),np.uint8)),[])

    def test_public_image(self):
        image=cv2.imread(str(ROOT/'assets/test-basketball.png'));self.assertIsNotNone(image)
        begin=time.monotonic();people=self.detector.detect(image)
        EVIDENCE.update(public_image_people=len(people),inference_ms=round((time.monotonic()-begin)*1000,1),
                        peak_rss_mb=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024,1))
        self.assertGreaterEqual(len(people),1)
        self.assertLess(EVIDENCE['peak_rss_mb'],2048)
        for p in people:
            self.assertTrue(math.isfinite(p['body_yaw_deg']))
            x1,y1,x2,y2=p['bbox_xyxy'];h,w=image.shape[:2]
            self.assertTrue(0<=x1<x2<=w and 0<=y1<y2<=h)


if __name__=='__main__':
    result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromModule(__import__(__name__)))
    (ROOT/'test-result.json').write_text(json.dumps(dict(passed=result.wasSuccessful(),tests=result.testsRun,
                                                       camera_tested=False,motion_enabled=False,**EVIDENCE),indent=2))
    raise SystemExit(0 if result.wasSuccessful() else 1)
