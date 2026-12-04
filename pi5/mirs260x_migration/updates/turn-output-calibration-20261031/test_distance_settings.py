"""Known straight-line measurement, reversible ratio and execution units."""
import math,sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent/'candidate/tools'))
import distance_settings as d

class DistanceSettings(unittest.TestCase):
    def test_measurement_ratio_and_auto_disable(self):
        self.assertEqual(d.map_distance_scale(False),.30407953723132325)
        self.assertEqual(d.map_distance_scale(True),1.)
        self.assertTrue(d.status(False)['active']);self.assertFalse(d.status(True)['active'])
    def test_one_metre_forward_from_arbitrary_position_and_heading(self):
        for angle in (0.,math.pi/2,math.pi,-math.pi/2,.7):
            p={'x':120.,'y':-50.,'a':angle};goal,scale=d.forward_goal(p,1.,20.,False)
            self.assertAlmostEqual(math.dist((p['x'],p['y']),goal),.30407953723132325)
            self.assertAlmostEqual(goal[0]-p['x'],scale*math.cos(angle))
            self.assertAlmostEqual(goal[1]-p['y'],scale*math.sin(angle))
    def test_twenty_metre_request(self):
        goal,scale=d.forward_goal({'x':0.,'y':0.,'a':0.},20.,20.,False)
        self.assertEqual(goal,[6.081590744626465,0.])
        with self.assertRaises(ValueError):d.forward_goal({'x':0.,'y':0.,'a':0.},20.01,20.,False)
    def test_no_correction_after_restoring_encoders(self):
        goal,scale=d.forward_goal({'x':0.,'y':0.,'a':0.},1.,20.,True)
        self.assertEqual((goal,scale),([1.,0.],1.))
    def test_switch_is_reversible(self):
        original=d.DISTANCE_CORRECTION_ENABLED
        try:
            d.DISTANCE_CORRECTION_ENABLED=False
            self.assertEqual(d.map_distance_scale(False),1.)
        finally:d.DISTANCE_CORRECTION_ENABLED=original
    def test_arrival_tolerance_uses_same_ratio(self):
        scale=d.map_distance_scale(False)
        self.assertAlmostEqual(d.arrival_tolerance_map(1.,scale),.015203976861566163)
        self.assertAlmostEqual(d.arrival_tolerance_map(20.,scale),.12*scale)
        self.assertGreater(.1*scale,d.arrival_tolerance_map(1.,scale))
        self.assertLess(.04*scale,d.arrival_tolerance_map(1.,scale))
    def test_bad_distances_and_settings_are_rejected(self):
        p={'x':0.,'y':0.,'a':0.}
        for v in (-1.,0.,math.nan,math.inf,True,'1',None):
            with self.assertRaises(ValueError):d.forward_goal(p,v,20.,False)
        for args in ((1,1.,.3),(True,0.,.3),(True,1.,math.inf),(True,1e-308,1e308)):
            with self.assertRaises(ValueError):d.validate(*args)

if __name__=='__main__':unittest.main(verbosity=2)
