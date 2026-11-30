import sys
from pathlib import Path
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np

HERE=Path(__file__).resolve().parent
sys.path[:0]=[str(HERE/'candidate/tools/camera_identity_approach'),str(HERE/'candidate/tools'),
             str(HERE/'candidate/tools/camera_approach')]
import recognition_settings as config
from identity import IdentitySession
import visual_range


def vector(similarity=1.):
    result=np.zeros(128,dtype=np.float32)
    result[0]=similarity;result[1]=(1-similarity**2)**.5
    return result


class RecognitionTests(unittest.TestCase):
    def test_config_roundtrip_and_validation(self):
        with tempfile.TemporaryDirectory(dir=HERE) as directory:
            path=Path(directory)/'settings.json'
            settings=config.RecognitionSettings(**config.RELAXED)
            config.save_settings(settings,path)
            self.assertEqual(config.load_settings(path),settings)
            path.write_text('{"typo": 1}')
            with self.assertRaises(TypeError):config.load_settings(path)
        for change in ({'confirm_hits':0},{'enroll_hits':1},{'face_match_threshold':float('nan')},
                       {'face_match_threshold':True},{'max_people':1.5}):
            with self.assertRaises(ValueError):config.RecognitionSettings(**change)

    def test_relaxed_match_and_standard_restore(self):
        relaxed=IdentitySession();relaxed.references['P01']=vector()
        self.assertEqual(relaxed.update([vector(.42)],now=1)[0]['person_id'],'P01')
        standard=IdentitySession(threshold=.45,margin=.08,enroll_hits=3,confirm_hits=2)
        standard.references['P01']=vector()
        self.assertIsNone(standard.update([vector(.42)],now=1)[0]['person_id'])
        self.assertIsNone(standard.update([vector()],now=2)[0]['person_id'])
        self.assertEqual(standard.update([vector()],now=2.1)[0]['person_id'],'P01')

    def test_enrollment_needs_two_observations_and_missing_face_is_not_selected(self):
        session=IdentitySession()
        self.assertIsNone(session.update([vector()],now=1)[0]['person_id'])
        self.assertEqual(session.update([vector()],now=1.1)[0]['person_id'],'P01')
        session.select('P01')
        missing=session.update([None],now=1.2)
        self.assertIsNone(missing[0]['person_id'])
        self.assertEqual(session.public(missing,True)['state'],'waiting')

    def test_ambiguous_or_duplicate_people_are_not_confirmed(self):
        session=IdentitySession();session.references['P01']=vector()
        result=session.update([vector(),vector()],now=1)
        self.assertTrue(all(p['person_id'] is None for p in result))
        session.references['P02']=vector(.99)
        self.assertIsNone(session.update([vector()],now=2)[0]['person_id'])

    def test_invalid_vectors_are_rejected(self):
        session=IdentitySession();session.references['P01']=vector()
        for value in ([float('nan')]*128,[0.]*128,[1.]*127):
            self.assertIsNone(session.update([value],now=1)[0]['person_id'])

    def test_relaxed_pose_size_and_reference(self):
        class Camera:
            source='test';person_id='P01';yaw=29.;pitch=36.;bbox=(628.,320.,28.,28.)
            seq=0;stamp=0.
            def valid(self,now,config):
                if now-self.stamp>.5:raise ValueError('stale')
        camera=Camera();target=visual_range.VisualTarget(SimpleNamespace(image_width=1280),stop_distance=1.)
        for sequence,stamp in enumerate((1.,1.35,1.7)):
            camera.seq=sequence;camera.stamp=stamp
            ready=target.reference(camera,stamp)
        self.assertTrue(ready)
        with self.assertRaises(ValueError):target.check(camera,2.3)
        camera.person_id='P02'
        with self.assertRaises(ValueError):target.check(camera,1.7)
        camera.person_id='P01'
        with patch.object(visual_range,'SETTINGS',config.RecognitionSettings()):
            with self.assertRaises(ValueError):visual_range.VisualTarget(SimpleNamespace(image_width=1280),stop_distance=1.).check(camera,1.7)


if __name__=='__main__':unittest.main(verbosity=2)
