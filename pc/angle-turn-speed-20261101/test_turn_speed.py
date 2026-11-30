import math,sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent/'candidate/tools'))
from staged_turn import StagedTurn,turn_profile
from turn_settings import SETTINGS,validate

class TurnSpeedTests(unittest.TestCase):
    def test_90_degree_boundary_both_directions(self):
        for sign in (-1,1):
            for degrees,profile,speed in ((5,'slow',.4),(30,'slow',.4),(89.99,'slow',.4),(90,'fast',1.),(135,'fast',1.),(180,'fast',1.)):
                selected,command,rate=turn_profile(sign*math.radians(degrees),1.)
                self.assertEqual(selected,profile);self.assertAlmostEqual(command,sign*speed);self.assertGreater(rate,0.)
    def test_lower_global_cap_and_bad_inputs(self):
        self.assertAlmostEqual(turn_profile(1.5*math.pi,1.)[1],-1.)
        self.assertAlmostEqual(abs(turn_profile(math.pi,.8)[1]),.8)
        self.assertAlmostEqual(abs(turn_profile(.2,.2)[1]),.2)
        for error,limit in ((math.nan,1),(1,0),(1,math.inf)):
            with self.assertRaises(ValueError):turn_profile(error,limit)
    def test_reselect_slow_after_large_turn_stops(self):
        turn=StagedTurn();turn.start(math.radians(135),0.,0.,1.)
        self.assertEqual(turn.speed_profile,'fast');self.assertEqual(turn.command(0.),1.)
        end=turn.pulse_seconds;self.assertEqual(turn.command(end),0.)
        turn.observe(math.radians(30),math.radians(105),end+.6)
        self.assertEqual(turn.speed_profile,'slow');self.assertEqual(turn.command(end+.6),.4)
    def test_slow_time_uses_its_own_estimated_rate(self):
        turn=StagedTurn();turn.start(math.radians(60),0.,0.,1.)
        expected=48./SETTINGS['slow_estimated_deg_s']
        self.assertAlmostEqual(turn.pulse_seconds,expected)
        self.assertEqual(turn.angular,.4)
    def test_small_angle_fine_pulse_and_zero(self):
        turn=StagedTurn();turn.start(math.radians(-10),0.,0.,1.)
        self.assertEqual(turn.phase,'fine');self.assertEqual(turn.command(0.),-.4)
        self.assertEqual(turn.command(turn.pulse_seconds),0.)
        turn.observe(math.radians(-2),math.radians(-8),turn.pulse_seconds+.6)
        self.assertEqual(turn.command(2.),0.);self.assertFalse(turn.active())
    def test_no_resume_before_new_observation_and_limits(self):
        turn=StagedTurn();turn.start(math.pi/2,0.,0.,1.);turn.command(0.)
        stop=turn.pulse_seconds;turn.command(stop)
        self.assertEqual(turn.command(stop+.2),0.)
        with self.assertRaises(ValueError):turn.observe(.1,1.,stop+.2)
        self.assertEqual(turn.command(stop+.3),0.)
        for edit in ({'slow_angular_speed':1.1},{'fast_threshold_deg':181},{'slow_estimated_deg_s':0.}):
            settings=dict(SETTINGS);settings.update(edit)
            with self.assertRaises(ValueError):validate(settings)

if __name__=='__main__':unittest.main(verbosity=2)
