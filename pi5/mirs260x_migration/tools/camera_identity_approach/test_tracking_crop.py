import unittest
from tracking_crop import region,restore


class Tests(unittest.TestCase):
    def test_restore_face_coordinates_to_full_calibration_image(self):
        people=[dict(bbox_xyxy=[80,20,280,700],face_bbox_xywh=[120.,30.,80.,90.],person_id='P01')]
        result=restore(people,300,1280,720)[0]
        self.assertEqual(result['face_bbox_xywh'],[420.,30.,80.,90.])
        self.assertEqual(result['bbox_xyxy'],[380,20,580,700])
        self.assertEqual(result['source_width'],1280)
        self.assertEqual(result['person_id'],'P01')

    def test_region_is_bounded_and_restoration_never_assigns_identity(self):
        lo,hi=region([0,20,250,600],1280)
        self.assertEqual(lo,0);self.assertLess(hi,1280)
        result=restore([dict(bbox_xyxy=[0,0,50,100],person_id=None,face_bbox_xywh=None)],lo,1280,720)[0]
        self.assertIsNone(result['person_id']);self.assertIsNone(result['face_bbox_xywh'])

if __name__=='__main__':unittest.main(verbosity=2)
