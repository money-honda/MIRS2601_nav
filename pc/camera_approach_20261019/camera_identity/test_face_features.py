"""SFace load/alignment checks, using synthetic images and landmark fixtures."""
import unittest
from types import SimpleNamespace
import numpy as np
from face_identity import FaceFeatures,face_row


class FeatureTests(unittest.TestCase):
    def test_landmark_mapping_and_small_faces(self):
        points=[SimpleNamespace(x=.5,y=.5) for _ in range(468)]
        for i in [33,133]:points[i]=SimpleNamespace(x=.25,y=.3)
        for i in [362,263]:points[i]=SimpleNamespace(x=.75,y=.3)
        points[1]=SimpleNamespace(x=.5,y=.55)
        points[61]=SimpleNamespace(x=.3,y=.8);points[291]=SimpleNamespace(x=.7,y=.8)
        row=face_row(points,(20,10,120,110),(160,160,3))
        np.testing.assert_allclose(row[4:],[45,40,95,40,70,65,50,90,90,90,1])
        self.assertIsNone(face_row(points,(0,0,20,20),(160,160,3)))

    def test_model_load_and_feature_shape(self):
        features=FaceFeatures()
        a=features.model.feature(np.full((112,112,3),128,np.uint8)).copy().reshape(-1)
        self.assertEqual(a.size,128);self.assertTrue(np.all(np.isfinite(a)))
        self.assertGreater(np.linalg.norm(a),0)
        self.assertIsNone(features.extract(np.zeros((160,160,3),np.uint8),None,None,None))


if __name__=='__main__':unittest.main(verbosity=2)
