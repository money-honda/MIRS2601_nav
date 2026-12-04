import ast
import ctypes
import math
from pathlib import Path
import re
import sys
import unittest

ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'candidate/tools'))
sys.path.insert(1,str(ROOT/'current/tools'))
from staged_turn import StagedTurn,turn_profile
from turn_settings import SETTINGS as TURN,TURN_SETTINGS_ID
import distance_settings as distance
import motion_settings as motion


class Changes(unittest.TestCase):
    def stop(self,t,now):
        t.command(now)
        end=now+t.pulse_seconds
        self.assertEqual(t.command(end),0.)
        return end

    def test_small_and_medium_remainder_are_one_full_low_speed_pulse(self):
        for sign in (-1,1):
            for deg in (4,10,18,30,60,89.9):
                t=StagedTurn();t.start(sign*math.radians(deg),0.,0.,1.)
                self.assertEqual(t.phase,'fine');self.assertEqual(t.speed_profile,'slow')
                self.assertAlmostEqual(t.pulse_seconds,max(.1,deg/TURN['fine_estimated_deg_s']))
                self.assertEqual(t.command(0.),sign*.4)
                self.assertEqual(t.command(t.pulse_seconds-.00001),sign*.4)
                self.assertEqual(t.command(t.pulse_seconds),0.)
                if deg>10:self.assertGreater(t.pulse_seconds,.2)

    def test_large_turn_then_one_whole_remainder(self):
        for sign in (-1,1):
            t=StagedTurn();t.start(sign*math.radians(135),0.,0.,1.)
            self.assertEqual(t.phase,'coarse');self.assertEqual(t.command(0.),sign)
            end=self.stop(t,0.);now=end+.6
            t.observe(sign*math.radians(27),sign*math.radians(108),now)
            self.assertEqual(t.phase,'fine');self.assertAlmostEqual(t.pulse_seconds,27/TURN['fine_estimated_deg_s'])
            self.assertEqual(t.command(now),sign*.4)
            end=self.stop(t,now)
            t.observe(sign*math.radians(2),sign*math.radians(133),end+.6)
            self.assertFalse(t.active());self.assertEqual(t.command(end+.6),0.)
            self.assertEqual(t.fine_count,1)

    def test_no_repeated_micro_turn_when_one_correction_misses(self):
        t=StagedTurn();t.start(math.radians(18),0.,0.,1.)
        end=self.stop(t,0.)
        with self.assertRaisesRegex(ValueError,'一度の残角補正'):
            t.observe(math.radians(4),math.radians(14),end+.6)
        self.assertEqual(t.command(end+.6),0.)

    def test_wait_for_stop_and_observation_still_required(self):
        t=StagedTurn();t.start(math.radians(18),0.,0.,1.)
        end=self.stop(t,0.)
        with self.assertRaises(ValueError):t.observe(.02,.29,end+.2)
        self.assertEqual(t.command(end+.2),0.)

    def test_three_degree_acceptance_and_time_safety(self):
        for deg in (0,2.99,3):
            t=StagedTurn();t.start(math.radians(deg),0.,0.,1.)
            self.assertFalse(t.active());self.assertEqual(t.command(0.),0.)
        settings=dict(TURN,fine_estimated_deg_s=1.)
        t=StagedTurn(settings)
        with self.assertRaisesRegex(ValueError,'一度に回す時間'):
            t.start(math.radians(20),0.,0.,1.)
        self.assertEqual(t.command(0.),0.)

    def test_arrival_radius_fixed_for_every_trip_length_and_scale(self):
        for length in (.01,.05,.1,.3,.99,1.,1.01,2.,10.,20.):
            for scale in (.5,1.,1.029461486230028,2.):
                self.assertEqual(distance.arrival_tolerance_map(length,scale),.12)
        radius=distance.arrival_tolerance_map(.1,1.)
        self.assertLessEqual(math.hypot(.072,.096),radius)
        self.assertGreater(math.hypot(.120001,0),radius)
        self.assertEqual(distance.status(False)['arrival_radius_m'],.12)

    def test_distance_goal_calibration_and_nonarrival_helpers_preserved(self):
        def functions(path):
            return {n.name:ast.dump(n,include_attributes=False) for n in ast.parse(path.read_text(encoding='utf-8')).body
                    if isinstance(n,ast.FunctionDef)}
        a=functions(ROOT/'current/tools/distance_settings.py')
        b=functions(ROOT/'candidate/tools/distance_settings.py')
        self.assertEqual(set(a),set(b))
        self.assertEqual({n for n in a if a[n]!=b[n]},{'arrival_tolerance_map'})
        goal,scale=distance.forward_goal({'x':0.,'y':0.,'a':0.},1.,20.,False)
        self.assertAlmostEqual(goal[0],1.029461486230028)

    def test_forward_floor_is_40_and_speed_request_and_gain_unchanged(self):
        header=(ROOT/'candidate/firmware/mirs_esp_pio/include/open_loop_control.hpp').read_text(encoding='utf-8')
        gain=float(re.search(r'\bOPEN_LOOP_GAIN\s*=\s*([.\d]+);',header)[1])
        self.assertEqual(gain,300.)
        self.assertEqual(motion.MIN_LINEAR_SPEED,motion.MAX_LINEAR_SPEED)
        self.assertEqual(motion.MIN_LINEAR_SPEED,.10)
        for side in ('L','R'):
            self.assertEqual(float(re.search(r'OPEN_LOOP_FORWARD_MIN_PWM_'+side+r'\s*=\s*([.\d]+);',header)[1]),40.)
        self.assertFalse(motion.OBSTACLE_STOP_ENABLED)
        self.assertEqual(motion.MAX_ANGULAR_SPEED,1.)

    def test_turn_speeds_and_motor_floor_timing_model_preserved(self):
        self.assertEqual(turn_profile(math.pi,1.)[1],1.)
        self.assertEqual(turn_profile(.5,1.)[1],.4)
        self.assertEqual(TURN['slow_min_pwm'],35.)
        self.assertEqual(TURN['fast_min_pwm'],60.)
        self.assertAlmostEqual(turn_profile(.5,.2)[2],turn_profile(.5,.4)[2])


if __name__=='__main__':unittest.main(verbosity=2)
