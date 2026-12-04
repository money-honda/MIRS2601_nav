import unittest
from gaze_surface_track import SurfaceTrack,ReflectionPending

def points(r):return [(r+delta,0.) for delta in (-.001,0.,.001)]

class ContinuityTests(unittest.TestCase):
    def track(self,r=4.):
        t=SurfaceTrack('test','GAZE_TEST',100.,r,0.);t.update(points(r),100.,100.);return t
    def test_clear_temporal_match_selected(self):
        t=self.track();d=t.update(points(4.)+points(4.12),100.1,100.1)
        self.assertAlmostEqual(d['distance_m'],4.)
    def test_equal_matches_wait_without_switching(self):
        t=self.track(4.06)
        with self.assertRaises(ReflectionPending):t.update(points(4.)+points(4.12),100.1,100.1)
        self.assertFalse(t.failed);self.assertAlmostEqual(t.x,4.06)
    def test_persistent_ambiguity_ends_tracking(self):
        t=self.track(4.06)
        with self.assertRaises(ValueError):t.update(points(4.)+points(4.12),100.4,100.4)
        self.assertTrue(t.failed)
    def test_initial_ambiguity_not_resolved_by_nearest(self):
        t=SurfaceTrack('test','GAZE_TEST',100.,4.06,0.)
        with self.assertRaises(ValueError):t.update(points(4.)+points(4.12),100.,100.)
    def test_unique_reflection_can_return_after_ambiguity(self):
        t=self.track(4.06)
        with self.assertRaises(ReflectionPending):t.update(points(4.)+points(4.12),100.1,100.1)
        self.assertEqual(t.update(points(4.06),100.2,100.2)['frames'],2)

if __name__=='__main__':unittest.main()
