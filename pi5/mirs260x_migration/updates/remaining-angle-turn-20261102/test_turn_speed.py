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

    def test_pwm_floor_controls_timing_when_global_cap_is_lower(self):
        # The same PWM35 floor at .2/.4 rad/s means the same provisional
        # physical rate, not a doubled pulse at the lower requested speed.
        for sign in (-1,1):
            self.assertAlmostEqual(turn_profile(sign*.5,.2)[2],turn_profile(sign*.5,.4)[2])
            self.assertAlmostEqual(turn_profile(sign*math.pi,.8)[2],turn_profile(sign*math.pi,1.)[2])
            self.assertAlmostEqual(turn_profile(sign*math.pi,.5)[2],SETTINGS['slow_estimated_deg_s'])

    def test_timing_model_matches_actual_firmware_constants(self):
        import re
        root=Path(__file__).resolve().parent
        header=(root/'candidate/firmware/mirs_esp_pio/include/open_loop_control.hpp').read_text(encoding='utf-8')
        for key,name in [('pwm_gain','OPEN_LOOP_GAIN'),('slow_min_pwm','OPEN_LOOP_SLOW_TURN_MIN_PWM_L'),
                         ('fast_min_pwm','OPEN_LOOP_TURN_MIN_PWM_L'),('max_pwm','OPEN_LOOP_MAX_PWM'),
                         ('fast_wheel_speed','OPEN_LOOP_FAST_TURN_WHEEL_SPEED')]:
            self.assertEqual(SETTINGS[key],float(re.search(r'\b'+name+r'\s*=\s*([.\d]+);',header)[1]))

    def test_each_stop_reselects_from_new_remaining_angle(self):
        for sign in (-1,1):
            turn=StagedTurn();turn.start(sign*math.radians(150),0.,0.,1.)
            now=0.;heading=0.
            for remaining,expected in [(100,'fast'),(40,'slow'),(10,'slow'),(2,'slow')]:
                turn.command(now);stop=now+turn.pulse_seconds
                self.assertEqual(turn.command(stop),0.)
                now=stop+.6;new_heading=sign*math.radians(150-remaining)
                turn.observe(sign*math.radians(remaining),new_heading,now)
                if remaining>3:
                    self.assertEqual(turn.speed_profile,expected)
                    self.assertAlmostEqual(turn.command(now),sign*(1. if expected=='fast' else .4))
                else:
                    self.assertFalse(turn.active());self.assertEqual(turn.command(now),0.)

    def test_small_overshoot_reverses_only_after_stop(self):
        turn=StagedTurn();turn.start(math.radians(10),0.,0.,1.)
        self.assertEqual(turn.command(0.),.4)
        stop=turn.pulse_seconds;self.assertEqual(turn.command(stop),0.)
        self.assertEqual(turn.command(stop+.2),0.)
        turn.observe(math.radians(-4),math.radians(14),stop+.6)
        self.assertEqual(turn.command(stop+.6),-.4)

    def test_wall_integration_and_stop_observation_code_preserved(self):
        import ast
        root=Path(__file__).resolve().parent
        before=ast.parse((root/'current/tools/pin_navigation.py').read_text(encoding='utf-8'))
        after=ast.parse((root/'candidate/tools/pin_navigation.py').read_text(encoding='utf-8'))
        def methods(tree):
            return {n.name:ast.dump(n,include_attributes=False) for c in tree.body if isinstance(c,ast.ClassDef)
                    for n in c.body if isinstance(n,(ast.FunctionDef,ast.AsyncFunctionDef))}
        a,b=methods(before),methods(after)
        self.assertEqual(set(a),set(b))
        changed={n for n in a if a[n]!=b[n]}
        self.assertEqual(changed,{'control','tick'})
        for method in ['make_grid','dispatch','plan_path','control_turn','zero','ready']:
            self.assertEqual(a[method],b[method],method)

if __name__=='__main__':unittest.main(verbosity=2)
