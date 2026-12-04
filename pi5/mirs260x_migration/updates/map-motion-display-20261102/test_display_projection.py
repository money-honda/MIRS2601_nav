import math
from pathlib import Path
from types import SimpleNamespace as S
import sys
import unittest

sys.path.insert(0, str(Path(__file__).parent / 'candidate/tools'))
sys.path.insert(1, str(Path(__file__).parent / 'current/tools'))
from scan_display_projection import compose, interpolate, project_motion_scan, scan_timing
from scan_projection import project_scan

START = 1793608000000000000
EXT = {'x': .005, 'y': -.005, 'a': math.pi}
IDENTITY = {'x': 0., 'y': 0., 'a': 0.}


def trajectory(t, v=.1, w=1.):
    return {'x': v / w * math.sin(w*t) if w else v*t,
            'y': v / w * (1-math.cos(w*t)) if w else 0., 'a': w*t}


def ray_distance(p, a):
    c, s = math.cos(a), math.sin(a)
    candidates = []
    for coord, lo, hi, direction in [(p['x'], -4., 6., c), (p['y'], -3., 5., s)]:
        if abs(direction) > 1e-12:
            candidates.extend(d for bound in (lo, hi) if (d := (bound-coord)/direction) > 0)
    return min(candidates)


def synthetic_scan(order='reverse', v=.1, w=1., count=1080, duration=.1):
    scan = S(header=S(stamp=S(sec=START//10**9, nanosec=START%10**9), frame_id='laser'),
             angle_min=-math.pi, angle_increment=2*math.pi/(count-1),
             range_min=.05, range_max=40., time_increment=duration/(count-1), ranges=[])
    for i in range(count):
        t = duration * ((count-1-i) if order == 'reverse' else i)/(count-1)
        p = compose(trajectory(t, v, w), EXT)
        scan.ranges.append(ray_distance(p, p['a'] + scan.angle_min + i*scan.angle_increment))
    return scan


def wall_error(points):
    return sum(min(abs(x+4), abs(x-6), abs(y+3), abs(y-5)) for x,y in points)/len(points)


class ProjectionTests(unittest.TestCase):
    def lookup(self, target, source, ns):
        self.calls.append((target, source, ns))
        t = (ns-START)*1e-9
        if (target, source) == ('map', 'odom'):
            return IDENTITY
        p = trajectory(t, self.v, self.w)
        return compose(p, EXT) if source == 'laser' else p

    def setUp(self):
        self.calls=[]; self.v=.1; self.w=1.

    def test_rotating_wall_distortion_reproduced_and_removed(self):
        scan=synthetic_scan()
        old=project_scan(scan,compose(trajectory(0),EXT))
        packet=project_motion_scan(scan,self.lookup)
        self.assertGreater(wall_error(old), .08)
        self.assertLess(wall_error(packet['points']), 1e-5)
        self.assertLessEqual(len(self.calls),15)
        self.assertEqual(packet['pose_stamp'],{'sec':START//10**9,'nanosec':100000000})
        self.assertAlmostEqual(packet['robot_pose']['a'],.1)

    def test_translation_and_both_rotation_directions(self):
        for v,w in [(.1,0.),(0.,1.),(0.,-1.),(.1,-1.)]:
            self.v,self.w=v,w
            scan=synthetic_scan(v=v,w=w)
            self.assertLess(wall_error(project_motion_scan(scan,self.lookup)['points']),1e-5)

    def test_forward_order_supported_and_wrong_order_is_detectable(self):
        scan=synthetic_scan(order='forward')
        self.assertLess(wall_error(project_motion_scan(scan,self.lookup,'forward')['points']),1e-5)
        self.assertGreater(wall_error(project_motion_scan(scan,self.lookup,'reverse')['points']),.1)

    def test_stationary_matches_existing_projection(self):
        self.v=self.w=0.
        scan=synthetic_scan(v=0.,w=0.)
        before=project_scan(scan,EXT)
        after=project_motion_scan(scan,self.lookup)['points']
        self.assertLess(max(math.dist(a,b) for a,b in zip(before,after)),1e-12)

    def test_one_map_correction_for_entire_scan(self):
        scan=synthetic_scan()
        correction={'x':2.,'y':-1.,'a':.3}
        def lookup(target,source,ns):
            return correction if (target,source)==('map','odom') else self.lookup(target,source,ns)
        base=project_motion_scan(scan,self.lookup)
        shifted=project_motion_scan(scan,lookup)
        expected=[compose(correction,{'x':x,'y':y,'a':0}) for x,y in base['points']]
        self.assertLess(max(math.hypot(p[0]-q['x'],p[1]-q['y']) for p,q in zip(shifted['points'],expected)),1e-12)

    def test_yaw_wrap_uses_short_arc(self):
        p=interpolate({'x':0,'y':0,'a':math.pi-.01},{'x':0,'y':0,'a':-math.pi+.01},.5)
        self.assertAlmostEqual(p['a'],math.pi)

    def test_no_extrapolation_when_end_transform_missing(self):
        scan=synthetic_scan()
        def missing(target,source,ns):
            if ns>START+90000000:raise LookupError('future transform')
            return self.lookup(target,source,ns)
        with self.assertRaises(LookupError):project_motion_scan(scan,missing)

    def test_zero_duration_and_invalid_ranges(self):
        scan=synthetic_scan();scan.time_increment=0.
        scan.ranges[0]=float('inf');scan.ranges[2]=float('nan');scan.ranges[4]=0.
        packet=project_motion_scan(scan,self.lookup)
        self.assertEqual(packet['method'],'tf_at_scan_timestamp')
        self.assertEqual(len(packet['points']),537)
        for t,s,n in self.calls:self.assertEqual(n,START)

    def test_invalid_timing_rejected(self):
        scan=synthetic_scan()
        for dt in [-1.,float('nan'),.001]:
            scan.time_increment=dt
            with self.assertRaises(ValueError):scan_timing(scan)
        with self.assertRaises(ValueError):project_motion_scan(synthetic_scan(),self.lookup,'unknown')


if __name__=='__main__':
    unittest.main(verbosity=2)
