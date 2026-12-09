import math,unittest
from gaze_surface_track import SurfaceTrack,ReflectionPending

def pts(r,b=0.):return [(r*math.cos(b+i*.01-.05),r*math.sin(b+i*.01-.05)) for i in range(11)]

class CameraHint(unittest.TestCase):
    def track(self):
        t=SurfaceTrack('s','p',100.,3.,0.);t.update(pts(3.),100.,100.);return t
    def test_bench_dead_reckoning_ignores_lost_reflection(self):
        import gaze_surface_track as g
        g.DEAD_RECKON=True
        try:
            t=self.track()
            for i in range(1,11):d=t.update([],100.+.1*i,100.+.1*i,.1,0.)  # no reflection at all, 1 s at .1 m/s
            self.assertAlmostEqual(d['distance_m'],2.9,places=6)
        finally:g.DEAD_RECKON=False
    def test_short_gap_still_matches(self):
        t=self.track();self.assertEqual(t.update(pts(3.05),101.,101.)['frames'],2)
    def test_no_hint_keeps_fail_closed(self):
        t=self.track()
        with self.assertRaises(ValueError):t.update(pts(3.5),102.,102.)
    def test_gap_reacquires_in_camera_direction(self):
        t=self.track();t.hint=0.
        self.assertEqual(t.update(pts(3.3),102.,102.)['frames'],0)
        self.assertEqual(t.reacquired,1)
    def test_lost_reacquires_instead_of_pending(self):
        t=self.track();t.hint=0.
        d=t.update(pts(3.6),100.1,100.1);self.assertAlmostEqual(d['distance_m'],3.6,1)
    def test_other_direction_is_ignored(self):
        t=self.track();t.hint=math.radians(30)
        with self.assertRaises(ReflectionPending):t.update(pts(3.4),100.1,100.1)
    def test_wall_is_not_a_person(self):
        wall=[(3.3,y/100) for y in range(-45,46,3)];t=self.track();t.hint=0.
        with self.assertRaises(ReflectionPending):t.update(wall,100.1,100.1)
    def test_ambiguous_resolved_by_camera(self):
        t=self.track();t.hint=math.radians(1.5)
        d=t.update(pts(3.,math.radians(1.5))+pts(3.12,math.radians(-1.5)),100.1,100.1)
        self.assertGreater(d['bearing_rad'],0)
    def test_first_match_accepts_body_centre_offset(self):
        # acquire() gives the head column; the body group's centre is .10 m away (field log 2026-12-07)
        t=SurfaceTrack('s','p',100.,1.12,math.radians(-20.2))
        self.assertEqual(t.update(pts(1.12,math.radians(-15.2)),100.,100.)['frames'],1)
    def test_missing_reflection_waits_half_a_second(self):
        t=self.track()
        with self.assertRaises(ReflectionPending):t.update([],100.45,100.45)  # a 0.45 s lagged tick still waits
        with self.assertRaises(ValueError):t.update([],100.6,100.6)
    def test_later_match_stays_tight(self):
        t=self.track()
        with self.assertRaises(ReflectionPending):t.update(pts(3.,math.radians(2.5)),100.05,100.05)
if __name__=='__main__':unittest.main()
