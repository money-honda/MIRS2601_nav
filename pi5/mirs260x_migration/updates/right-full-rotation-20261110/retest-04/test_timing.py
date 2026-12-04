"""No ROS or hardware: measured turn-time correction and bounded output."""
import math
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parent/'candidate/tools'))
from timed_rotation import TimedRotation


class TimingTests(unittest.TestCase):
    def test_two_point_interpolation(self):
        r=TimedRotation(-360,1.)
        self.assertAlmostEqual(r.duration,6.338500461671489+(360-353)*(6.584997701847602-6.338500461671489)/(374-353))
        self.assertAlmostEqual(r.duration,6.42066620839686)
        self.assertEqual(r.angular,-1.)
        status=r.status(0.)
        self.assertTrue(status['timing_correction_applied'])
        self.assertEqual(status['reference_observed_degrees'],[353.,374.])
        self.assertFalse(status['actual_angle_measured'])
    def test_stops_after_corrected_time_and_stays_zero(self):
        r=TimedRotation(-360,1.)
        for i in range(65):self.assertEqual(r.command(100+i*.1),-1.)
        self.assertEqual(r.command(106.5),0.)
        self.assertEqual(r.command(200.),0.)
    def test_unmeasured_conditions_use_original_timing(self):
        for degrees,limit in ((360,1.),(-90,1.),(-360,.9),(90,.9)):
            r=TimedRotation(degrees,limit)
            self.assertAlmostEqual(r.duration,abs(math.radians(degrees)/limit))
            self.assertFalse(r.status(0)['timing_correction_applied'])
    def test_delay_stops_without_restart(self):
        r=TimedRotation(-360,1.);r.command(10.)
        with self.assertRaises(ValueError):r.command(10.3)
        self.assertEqual(r.command(10.4),0.)
    def test_limits(self):
        for degrees,limit in ((361,1.),(-361,1.),(0,1.),(-360,.1),(-360,2.),(True,1.)):
            with self.assertRaises(ValueError):TimedRotation(degrees,limit)


if __name__=='__main__':unittest.main(verbosity=2)
