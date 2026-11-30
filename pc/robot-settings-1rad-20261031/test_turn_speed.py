"""1 rad/s is shared by route control, the guard and person alignment."""
import ast
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace as S
import unittest

HERE=Path(__file__).resolve().parent;TOOLS=HERE/'candidate/tools'
sys.path[:0]=[str(TOOLS),str(TOOLS/'camera_approach')]
import motion_settings
import navigation_policy as policy
from front_obstacle_logic import StopGate
from robot_geometry import GEOMETRY,motion_clear
from pin_nav_core import heading_velocity
from staged_turn import StagedTurn
import turn_settings
from local_approach_settings import ApproachSettings,TurnPulse


class Twist:
    def __init__(self):self.linear=S(x=0.);self.angular=S(z=0.)


class Publisher:
    def __init__(self):self.values=[]
    def publish(self,message):self.values.append(message)


tree=ast.parse((TOOLS/'front_obstacle_stop.py').read_text(encoding='utf-8'))
cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='FrontStop')
method=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='tick')
scope=dict(vars(policy));scope.update(time=S(monotonic=lambda:100.),math=math,json=json,
    GEOMETRY=GEOMETRY,motion_clear=motion_clear,Twist=Twist,String=S)
exec(compile(ast.Module(body=[method],type_ignores=[]),'front_obstacle_stop.py','exec'),scope)
guard_tick=scope['tick']


def guard(w):
    command=Twist();command.angular.z=w
    node=S(command=command,command_at=100.,pending=None,scan_at=100.,clear=True,reason='clear',nearest=None,
           points=[],healthy=True,live=None,output=Publisher(),status=Publisher(),gate=StopGate(),
           firmware_mode_ok=True,firmware_mode_at=100.,fresh=lambda:True,endpoints=lambda:True)
    node.moving=lambda:abs(node.command.linear.x)+abs(node.command.angular.z)>1e-6
    return node


class TurnSpeedTests(unittest.TestCase):
    def test_shared_and_person_turn_settings_are_one_rad_per_second(self):
        self.assertEqual(policy.MAX_ANGULAR_SPEED,1.)
        self.assertEqual(policy.MIN_TURN_ANGULAR_SPEED,1.)
        self.assertEqual(ApproachSettings().angular_rps,1.)
        self.assertAlmostEqual(turn_settings.COARSE_ESTIMATED_TURN_DEG_S,180/math.pi)
        self.assertAlmostEqual(turn_settings.FINE_ESTIMATED_TURN_DEG_S,180/math.pi)
        self.assertFalse(turn_settings.TURN_RATE_CALIBRATED)

    def test_turn_directions_and_gentle_steering(self):
        for side in (-1,1):
            self.assertEqual(heading_velocity(side*.3,True),side*1.)
            self.assertEqual(heading_velocity(side*math.pi/2,True),side*1.)
            self.assertAlmostEqual(heading_velocity(side*.1,False),side*.09)
        self.assertEqual(heading_velocity(0.,True),0.)

    def test_time_calculation_uses_uncalibrated_one_rad_per_second(self):
        for side in (-1,1):
            turn=StagedTurn();turn.start(side*math.pi/2,0.,0.,policy.MAX_ANGULAR_SPEED)
            self.assertAlmostEqual(turn.pulse_seconds,math.radians(72.))
            self.assertEqual(turn.command(0.),side*1.)
            self.assertEqual(turn.command(turn.pulse_seconds),0.)
            self.assertEqual(turn.phase,'settling')

    def test_guard_uses_one_rad_ceiling_in_both_directions(self):
        for request in (-10.,-1.,0.,1.,10.):
            node=guard(request);guard_tick(node)
            self.assertEqual(node.output.values[-1].angular.z,max(-1.,min(1.,request)))
            self.assertEqual(node.output.values[-1].linear.x,0.)
            self.assertEqual(json.loads(node.status.values[-1].data)['max_angular_speed_rad_s'],1.)

    def test_guard_faults_still_stop_at_new_speed(self):
        for fault in ('stale_scan','invalid_scan','command_stale','endpoints','firmware','reverse','nan'):
            node=guard(1.)
            if fault=='stale_scan':node.fresh=lambda:False
            if fault=='invalid_scan':node.healthy=False
            if fault=='command_stale':node.command_at=99.
            if fault=='endpoints':node.endpoints=lambda:False
            if fault=='firmware':node.firmware_mode_ok=False
            if fault=='reverse':node.command.linear.x=-.1
            if fault=='nan':node.command.angular.z=math.nan
            guard_tick(node)
            self.assertEqual((node.output.values[-1].linear.x,node.output.values[-1].angular.z),(0.,0.),fault)

    def test_invalid_angular_limits_rejected(self):
        for value in (0.,-1.,True,math.nan,math.inf):
            with self.assertRaises(ValueError):motion_settings.validate(False,.2,.3,value)
        with self.assertRaises(ValueError):motion_settings.validate(False,.2,.3,1.,1.01)
        self.assertEqual(TurnPulse(ApproachSettings()).command(.2,0.,0.),(0.,-1.))


if __name__=='__main__':unittest.main(verbosity=2)
