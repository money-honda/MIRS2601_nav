"""Pure control tests. No ROS nodes, serial ports, or motor commands."""
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).parent/'candidate/tools'))
import motion_settings as settings
import navigation_policy as policy
from pin_nav_core import follow,heading_velocity


class FreeGrid:
    def segment(self,start,end):return True


class TurnControlTests(unittest.TestCase):
    def follow_error(self,error,distance=1.):
        return follow({'x':0.,'y':0.,'a':-error},[(0.,0.),(distance,0.)],1,FreeGrid())

    def test_reported_late_turn_stall_receives_minimum(self):
        error=.2611974238691891/.9
        v,w,_,arrived=self.follow_error(error)
        self.assertEqual(v,0.)
        self.assertAlmostEqual(w,.5)
        self.assertFalse(arrived)

    def test_both_turn_directions(self):
        for error in [-.29,.29]:
            v,w,_,_=self.follow_error(error)
            self.assertEqual(v,0.)
            self.assertAlmostEqual(w,math.copysign(.5,error))

    def test_angular_ceiling_still_applies(self):
        for error in [-2.,2.]:
            self.assertAlmostEqual(abs(self.follow_error(error)[1]),policy.MAX_ANGULAR_SPEED)

    def test_aligned_motion_has_zero_angular_output(self):
        v,w,_,_=self.follow_error(0.)
        self.assertGreater(v,0.)
        self.assertEqual(w,0.)

    def test_fine_steering_is_not_raised_to_turning_floor(self):
        v,w,_,_=self.follow_error(.1)
        self.assertGreater(v,0.)
        self.assertAlmostEqual(w,.09)

    def test_arrival_always_outputs_zero(self):
        v,w,_,arrived=self.follow_error(1.,.05)
        self.assertTrue(arrived)
        self.assertEqual((v,w),(0.,0.))

    def test_disabled_floor_reproduces_proportional_turn(self):
        with patch.object(policy,'MIN_TURN_ANGULAR_SPEED',0.):
            self.assertAlmostEqual(self.follow_error(.29)[1],.9*.29)

    def test_heading_tolerance_still_outputs_zero(self):
        for error in [-.019,0.,.019]:
            self.assertEqual(heading_velocity(error,True),0.)

    def test_threshold_still_controls_turn_to_translation(self):
        self.assertGreater(self.follow_error(.249)[0],0.)
        self.assertEqual(self.follow_error(.251)[0],0.)

    def test_thresholds_are_configurable(self):
        with patch.object(policy,'TURN_IN_PLACE_THRESHOLD_RAD',.08),patch.object(policy,'HEADING_TOLERANCE_RAD',.04):
            self.assertEqual(self.follow_error(.1)[:2],(0.,.5))
            self.assertEqual(self.follow_error(.03)[1],0.)

    def test_invalid_heading_does_not_produce_motion(self):
        for error in [float('nan'),float('inf'),-float('inf')]:
            with self.assertRaises(ValueError):heading_velocity(error,True)

    def test_invalid_minimum_is_rejected(self):
        for minimum in [-.1,.751,True,float('nan'),float('inf')]:
            with self.assertRaises(ValueError):settings.validate(False,.2,.3,.75,minimum,.25,.02)

    def test_invalid_thresholds_are_rejected(self):
        for threshold,tolerance in [(0.,.02),(.02,.02),(.01,.02),(4.,.02),(.25,0.),(.25,float('nan'))]:
            with self.assertRaises(ValueError):settings.validate(False,.2,.3,.75,.5,threshold,tolerance)

    def test_existing_operating_limits_are_preserved(self):
        self.assertEqual((settings.MIN_LINEAR_SPEED,settings.MAX_LINEAR_SPEED,settings.MAX_ANGULAR_SPEED),(.2,.3,.75))
        self.assertFalse(settings.OBSTACLE_STOP_ENABLED)
        self.assertFalse(policy.REVERSE_ENABLED)


if __name__=='__main__':unittest.main(verbosity=2)
