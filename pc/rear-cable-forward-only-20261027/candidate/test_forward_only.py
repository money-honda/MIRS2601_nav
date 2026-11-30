"""Forward-only routes and the real guard tick without importing ROS locally."""
import ast
import copy
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest

from front_obstacle_logic import StopGate
from navigation_policy import guarded_linear, POLICY_VERSION, REVERSE_ENABLED
import navigation_policy as policy
from pin_nav_core import choose_direction, follow
from robot_geometry import GEOMETRY, motion_clear

ROOT=Path(__file__).resolve().parent

class OpenGrid:
    def segment(self,a,b):return True

class Twist:
    def __init__(self):
        self.linear=NS(x=0.,y=0.,z=0.)
        self.angular=NS(x=0.,y=0.,z=0.)

class Publisher:
    def __init__(self):self.values=[]
    def publish(self,message):self.values.append(message)


def guard_tick(clock):
    # Compile the actual callback from the staged source. Only ROS imports are
    # avoided; command gating, StopGate and published fields are real code.
    tree=ast.parse((ROOT/'front_obstacle_stop.py').read_text(encoding='utf-8-sig'))
    cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='FrontStop')
    function=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='tick')
    scope={name:getattr(policy,name) for name in ('POLICY_VERSION','REVERSE_ENABLED','MIN_LINEAR_SPEED',
                                               'MAX_LINEAR_SPEED','AVOID_DISTANCE')}
    scope.update(time=NS(monotonic=lambda:clock[0]),math=math,json=json,Twist=Twist,String=NS,
                 GEOMETRY=GEOMETRY,motion_clear=motion_clear,guarded_linear=guarded_linear,
                 TransformException=RuntimeError)
    exec(compile(ast.Module(body=[function],type_ignores=[]),str(ROOT/'front_obstacle_stop.py'),'exec'),scope)
    return scope['tick']


def robot_with_command(linear,angular,clock):
    command=Twist();command.linear.x=linear;command.angular.z=angular
    live=NS(healthy=True,points=[],observed=lambda *a,**kw:True,direction_clear=lambda *a,**kw:(True,'clear'))
    robot=NS(pending=None,command=command,command_at=clock[0],scan_at=clock[0],clear=True,
             reason='clear',nearest=None,gate=StopGate(),points=[],healthy=True,live=live,
             output=Publisher(),status=Publisher(),known_free=lambda *a:True)
    robot.fresh=lambda:clock[0]-robot.scan_at<.5
    robot.endpoints=lambda:True
    robot.moving=lambda:abs(robot.command.linear.x)>1e-6 or abs(robot.command.angular.z)>1e-6
    return robot

class ForwardOnlyTests(unittest.TestCase):
    def test_policy_is_forward_only_and_versioned(self):
        self.assertEqual(POLICY_VERSION,9)
        self.assertIs(REVERSE_ENABLED,False)

    def test_near_and_far_goals_behind_choose_forward(self):
        for heading in (0.,.7,math.pi,-math.pi/2):
            pose={'x':2.,'y':3.,'a':heading}
            for distance in (.2,.49,.5,.51,2.):
                goal=[pose['x']-distance*math.cos(heading),pose['y']-distance*math.sin(heading)]
                self.assertEqual(choose_direction(pose,[[2.,3.],goal]),1)

    def test_behind_goal_turns_first_then_advances(self):
        path=[[0.,0.],[-.4,0.]]
        v,w,_,done=follow({'x':0.,'y':0.,'a':0.},path,1,OpenGrid())
        self.assertEqual(v,0.);self.assertGreater(abs(w),0.);self.assertFalse(done)
        v,w,_,done=follow({'x':0.,'y':0.,'a':math.pi},path,1,OpenGrid())
        self.assertGreater(v,0.);self.assertAlmostEqual(w,0.);self.assertFalse(done)

    def test_stale_reverse_route_flag_is_normalized_forward(self):
        path=[[0.,0.],[-.4,0.]]
        for heading in (0.,math.pi/2,math.pi,-math.pi/2):
            pose={'x':0.,'y':0.,'a':heading}
            self.assertEqual(follow(pose,path,1,OpenGrid(),direction=-1),
                             follow(pose,path,1,OpenGrid(),direction=1))
        self.assertEqual(follow({'x':0.,'y':0.,'a':0.},[[0.,0.],[1.,0.]],1,OpenGrid(),max_speed=-.1)[0],0.)

    def test_follow_never_emits_reverse_for_any_goal_heading(self):
        for degrees in range(360):
            angle=math.radians(degrees);path=[[0.,0.],[2.*math.cos(angle),2.*math.sin(angle)]]
            for direction in (-1,1):
                self.assertGreaterEqual(follow({'x':0.,'y':0.,'a':0.},path,1,OpenGrid(),direction=direction)[0],0.)

    def test_independent_speed_clamp_rejects_every_negative_request(self):
        for request in (-10.,-.3,-.1,-1e-12,0.):
            for angular in (-.3,0.,.3):
                self.assertEqual(guarded_linear(request,angular,None),0.)
        self.assertEqual(guarded_linear(.2,0.,None),.1)

    def test_actual_guard_tick_rejects_negative_and_angular_together(self):
        for request in (-10.,-.1,-1e-12):
            for angular in (-.3,0.,.3):
                clock=[100.];robot=robot_with_command(request,angular,clock)
                guard_tick(clock)(robot)
                output=robot.output.values[-1];status=json.loads(robot.status.values[-1].data)
                self.assertEqual((output.linear.x,output.angular.z),(0.,0.))
                self.assertFalse(status['allowed']);self.assertEqual(status['motion_reason'],'reverse_disabled')
                self.assertFalse(status['reverse_enabled']);self.assertEqual(status['reverse_limit_m'],0.)

    def test_guard_faults_still_latch_for_reverse_commands(self):
        for failure in ('scan_stale','invalid_scan','command_endpoints','command_stale'):
            clock=[100.];robot=robot_with_command(-.1,.3,clock)
            if failure=='scan_stale':robot.scan_at=99.
            if failure=='invalid_scan':robot.healthy=False
            if failure=='command_endpoints':robot.endpoints=lambda:False
            if failure=='command_stale':robot.command_at=99.
            guard_tick(clock)(robot)
            status=json.loads(robot.status.values[-1].data)
            self.assertTrue(robot.gate.latched,failure)
            self.assertEqual(status['reason'],'latched_stop')
            self.assertEqual(status['motion_reason'],'reverse_disabled')
            self.assertEqual((status['output_linear'],status['output_angular']),(0.,0.))

    def test_forward_and_rotation_still_stop_for_rear_obstacles(self):
        # This point is outside the cable mask's requested +/-25cm width.
        for linear,angular in ((.1,0.),(0.,.3),(0.,-.3)):
            clock=[100.];robot=robot_with_command(linear,angular,clock)
            robot.points=[(-.2,.4)]
            guard_tick(clock)(robot)
            status=json.loads(robot.status.values[-1].data)
            self.assertFalse(status['allowed'])
            self.assertEqual((status['output_linear'],status['output_angular']),(0.,0.))
            self.assertIn(status['motion_reason'],('body_obstacle','near_obstacle'))

    def test_fresh_forward_and_pure_rotation_still_allowed_in_clear_space(self):
        for linear,angular in ((.1,0.),(0.,.3),(0.,-.3)):
            clock=[100.];robot=robot_with_command(linear,angular,clock)
            guard_tick(clock)(robot)
            status=json.loads(robot.status.values[-1].data)
            self.assertTrue(status['allowed'])
            self.assertEqual((status['output_linear'],status['output_angular']),(linear,angular))

    def test_navigation_trace_and_other_safety_methods_preserved(self):
        baseline=ROOT/'baseline_pin_navigation.txt'
        def methods(path):
            tree=ast.parse(path.read_text(encoding='utf-8-sig'))
            cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='PinNavigation')
            return {n.name:n for n in cls.body if isinstance(n,ast.FunctionDef)}
        old,new=methods(baseline),methods(ROOT/'pin_navigation.py')
        self.assertEqual(set(old),set(new))
        for name in old.keys()-{'control','tick'}:
            self.assertEqual(ast.dump(old[name]),ast.dump(new[name]),name)
        adjusted=copy.deepcopy(new['control'])
        adjusted.body=[node for node in adjusted.body if not (isinstance(node,ast.If) and
                       isinstance(node.test,ast.UnaryOp) and isinstance(node.test.op,ast.Not) and
                       isinstance(node.test.operand,ast.Name) and node.test.operand.id=='REVERSE_ENABLED')]
        self.assertEqual(ast.dump(old['control']),ast.dump(adjusted))
        source=(ROOT/'pin_navigation.py').read_text(encoding='utf-8-sig')
        self.assertEqual(source.count('self.trace.record('),1)
        self.assertEqual(source.count('self.trace=NavigationTrace('),1)

if __name__=='__main__':unittest.main()
