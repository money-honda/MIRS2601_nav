import math,sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent/'candidate/tools'))
from staged_turn import StagedTurn,bearing_error
from turn_settings import SETTINGS,validate

class TurnTests(unittest.TestCase):
    def test_coarse_angle_from_goal_and_pose(self):
        p={'x':5.,'y':-3.,'a':0.}
        e=bearing_error(p,(5.,-2.));self.assertAlmostEqual(e,math.pi/2)
        t=StagedTurn();t.start(e,0.,10.,.5)
        self.assertEqual(t.phase,'coarse');self.assertAlmostEqual(t.pulse_seconds,72./SETTINGS["coarse_estimated_deg_s"])
        self.assertEqual(t.command(10.),.5);self.assertEqual(t.command(10.+t.pulse_seconds/2),.5)
        self.assertEqual(t.command(10.+t.pulse_seconds),0.);self.assertEqual(t.phase,'settling')
    def test_large_turn_has_bounded_single_pulse(self):
        t=StagedTurn(dict(SETTINGS,coarse_estimated_deg_s=10.));t.start(math.pi,0.,0.,.5);self.assertEqual(t.pulse_seconds,3.)
        self.assertEqual(t.command(0.),.5);self.assertEqual(t.command(3.),0.)
    def test_fine_pulse_starts_clock_when_first_commanded(self):
        t=StagedTurn();t.start(math.pi/2,0.,0.,.5);t.command(0.);t.command(3.)
        with self.assertRaises(ValueError):t.observe(.1,1.4,3.1)
        t.observe(.1,1.4,3.6);self.assertEqual(t.phase,'fine')
        self.assertEqual(t.command(3.9),.5)
        self.assertEqual(t.command(3.9+t.pulse_seconds),0.)
    def test_command_strength_does_not_implicitly_shorten_time(self):
        a=StagedTurn();a.start(math.pi/2,0.,0.,.5)
        b=StagedTurn();b.start(math.pi/2,0.,0.,1.)
        self.assertEqual(a.pulse_seconds,b.pulse_seconds)
        self.assertEqual(a.command(0.),.5);self.assertEqual(b.command(0.),1.)
    def test_measured_degrees_per_second_controls_duration(self):
        t=StagedTurn(dict(SETTINGS,coarse_estimated_deg_s=60.));t.start(math.pi/2,0.,0.,.5)
        self.assertAlmostEqual(t.pulse_seconds,72./60.)
        a=StagedTurn(dict(SETTINGS,fine_estimated_deg_s=30.));a.start(math.radians(10.),0.,0.,.5)
        b=StagedTurn(dict(SETTINGS,fine_estimated_deg_s=60.));b.start(math.radians(10.),0.,0.,.5)
        self.assertAlmostEqual(a.pulse_seconds,.2);self.assertAlmostEqual(b.pulse_seconds,.1)
    def test_wrap_and_right_turn(self):
        t=StagedTurn();t.start(-math.pi/2,0.,0.,.5);self.assertEqual(t.command(0.),-.5)
        p={'x':0.,'y':0.,'a':math.radians(179.)}
        self.assertAlmostEqual(bearing_error(p,(math.cos(math.radians(-179.)),math.sin(math.radians(-179.)))),math.radians(2.))
    def test_tolerance_finishes_at_zero(self):
        t=StagedTurn();t.start(math.radians(2.),0.,0.,.5)
        self.assertFalse(t.active());self.assertEqual(t.command(0.),0.)
    def test_no_new_observation_timeout(self):
        t=StagedTurn();t.start(1.,0.,0.,.5);t.command(0.);t.command(3.)
        with self.assertRaisesRegex(ValueError,'LiDAR'):t.command(8.1)
    def test_total_alignment_timeout(self):
        t=StagedTurn();t.start(1.,0.,0.,.5)
        with self.assertRaisesRegex(ValueError,'時間上限'):t.command(15.1)
    def test_repeated_no_progress_stops(self):
        t=StagedTurn();t.start(1.,0.,0.,.5);t.command(0.);t.command(2.)
        t.observe(1.,0.,2.6);t.command(2.7);t.command(4.7)
        with self.assertRaisesRegex(ValueError,'向きの変化'):t.observe(1.,0.,5.3)
    def test_wrong_direction_and_interrupt(self):
        t=StagedTurn();t.start(1.,0.,0.,.5);t.command(0.);t.command(2.)
        with self.assertRaisesRegex(ValueError,'旋回方向'):t.observe(1.2,-.2,2.6)
        t=StagedTurn();t.start(1.,0.,0.,.5);t.command(0.);t.interrupt(.2)
        self.assertEqual(t.command(.3),0.);t.observe(1.,0.,.8);self.assertEqual(t.no_progress,0)
    def test_invalid_settings_and_angles(self):
        for k,v in [('enabled',1),('coarse_estimated_deg_s',0.),('settle_seconds',6.),('fine_fraction',1.1),('max_fine_pulses',1.5),('fine_tolerance_deg',25.)]:
            with self.assertRaises(ValueError):validate(dict(SETTINGS,**{k:v}))
        for v in (math.nan,math.inf):
            with self.assertRaises(ValueError):StagedTurn().start(v,0.,0.,.5)

if __name__=='__main__':unittest.main(verbosity=2)
