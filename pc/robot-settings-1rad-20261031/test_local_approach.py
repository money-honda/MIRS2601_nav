import math,unittest
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent/'candidate/tools/camera_approach'))
from dataclasses import replace
from local_approach_settings import ApproachSettings,TurnPulse

class Tests(unittest.TestCase):
    def test_in_place_turn_uses_pulse_then_waits_for_new_exposure(self):
        s=ApproachSettings();turn=TurnPulse(s)
        self.assertEqual(turn.command(.2,9.7,10.),(0.,-s.angular_rps))
        self.assertEqual(turn.command(.2,9.7,10.05),(0.,-s.angular_rps))
        self.assertEqual(turn.command(.2,9.7,10.11),(0.,0.))
        self.assertEqual(turn.command(.2,10.15,10.5),(0.,0.))
        self.assertEqual(turn.command(.2,10.25,10.6),(0.,-s.angular_rps))
    def test_aligned_approach_is_forward_and_has_no_tiny_turn_command(self):
        turn=TurnPulse(ApproachSettings())
        self.assertEqual(turn.command(.03,10.,10.2),(.2,0.))
        self.assertEqual(turn.command(-.03,10.,10.2),(.2,0.))
    def test_turn_direction(self):
        self.assertEqual(TurnPulse(ApproachSettings()).command(-.2,10.,10.2),(0.,1.))
    def test_unsafe_or_nonfinite_settings_rejected(self):
        for field,value in [('linear_mps',.3),('angular_rps',1.01),('max_duration_s',0.),
                            ('stop_distance_m',.5),('stop_distance_m',.999),('reference_distance_m',1.),
                            ('turn_pulse_s',1.),('alignment_error',0.),('linear_mps',math.nan)]:
            with self.subTest(field=field,value=value),self.assertRaises(ValueError):replace(ApproachSettings(),**{field:value})

if __name__=='__main__':unittest.main(verbosity=2)
