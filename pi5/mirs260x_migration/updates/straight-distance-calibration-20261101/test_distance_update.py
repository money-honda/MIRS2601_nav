"""Measured displacement, not requested-distance divided by a fault stop."""
import math,sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent/'candidate/tools'))
import distance_settings as settings


class DistanceUpdateTests(unittest.TestCase):
    def test_ratio_comes_from_actual_map_and_floor_displacements(self):
        self.assertEqual(settings.MEASURED_REAL_DISTANCE_M,(1.065+1.08)/2)
        self.assertAlmostEqual(settings.map_distance_scale(False),1.104097443981705/1.0725)
        self.assertNotAlmostEqual(settings.map_distance_scale(False),1.1151642068667311/1.0725)

    def test_forward_goal_matches_heading_and_measured_ratio(self):
        for angle in (-math.pi,-1.13,0.,math.pi/2,math.pi):
            pose={'x':3.,'y':-2.,'a':angle}
            goal,scale=settings.forward_goal(pose,1.,20.,False)
            self.assertAlmostEqual((goal[0]-3.)*math.cos(angle)+(goal[1]+2.)*math.sin(angle),1.104097443981705/1.0725)
            self.assertAlmostEqual(-(goal[0]-3.)*math.sin(angle)+(goal[1]+2.)*math.cos(angle),0.)

    def test_arrival_tolerance_retains_physical_five_cm(self):
        scale=settings.map_distance_scale(False)
        self.assertAlmostEqual(settings.arrival_tolerance_map(1.,scale)/scale,.05)
        self.assertAlmostEqual(settings.arrival_tolerance_map(2.,scale)/scale,.12)

    def test_long_request_limit_stays_in_requested_metres(self):
        goal,scale=settings.forward_goal({'x':0.,'y':0.,'a':0.},20.,20.,False)
        self.assertAlmostEqual(goal[0]/scale,20.)
        with self.assertRaises(ValueError):settings.forward_goal({'x':0.,'y':0.,'a':0.},20.01,20.,False)

    def test_encoder_mode_automatically_uses_unscaled_distances(self):
        self.assertEqual(settings.map_distance_scale(True),1.)
        goal,scale=settings.forward_goal({'x':0.,'y':0.,'a':0.},1.,20.,True)
        self.assertEqual((goal,scale),([1.,0.],1.))

    def test_switch_off_restores_one_to_one(self):
        old=settings.DISTANCE_CORRECTION_ENABLED
        try:
            settings.DISTANCE_CORRECTION_ENABLED=False
            self.assertEqual(settings.map_distance_scale(False),1.)
        finally:settings.DISTANCE_CORRECTION_ENABLED=old

    def test_bad_inputs_rejected(self):
        pose={'x':0.,'y':0.,'a':0.}
        for distance in (0.,-1.,math.nan,math.inf,True,'1'):
            with self.assertRaises(ValueError):settings.forward_goal(pose,distance,20.,False)
        for values in ((1,.495,.55),(True,0.,.55),(True,.495,math.inf)):
            with self.assertRaises(ValueError):settings.validate(*values)


if __name__=='__main__':unittest.main(verbosity=2)
