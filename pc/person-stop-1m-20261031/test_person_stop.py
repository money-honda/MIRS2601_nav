"""Exercise the actual controller branch without ROS or physical motion."""
import ast
from dataclasses import replace
import math
from pathlib import Path
import statistics
import sys
import time
from types import SimpleNamespace
import unittest

HERE=Path(__file__).resolve().parent
CAMERA=HERE/'candidate/tools/camera_approach'
sys.path.insert(0,str(CAMERA))
from local_approach_settings import ApproachSettings,TurnPulse
from visual_range import VisualTarget

# Use the unchanged production control() implementation, with fake sensor and
# publisher boundaries. This test cannot import ROS or connect to a robot.
tree=ast.parse((CAMERA/'camera_lidar_navigation.py').read_text(encoding='utf-8'))
node=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='CameraLidarApproach')
methods=[n for n in node.body if isinstance(n,ast.FunctionDef) and n.name in ('control','finish')]
space={'time':time,'statistics':statistics,'OBSTACLE_STOP_ENABLED':False,
       'Twist':lambda:SimpleNamespace(linear=SimpleNamespace(x=0.),angular=SimpleNamespace(z=0.))}
exec(compile(ast.Module(body=methods,type_ignores=[]),str(CAMERA/'camera_lidar_navigation.py'),'exec'),space)


class Fixture:
    control=space['control'];finish=space['finish']
    def __init__(self,distance):
        self.settings=ApproachSettings();self.armed=True;self.motion_active=True
        self.started=time.monotonic()-.4;self.state='approaching';self.message=''
        self.visual=SimpleNamespace(reference_width=100.)
        self.config=SimpleNamespace(camera_x_m=.255)
        self.reference_ranges=[1.5];self.target=SimpleNamespace(stamp=100.)
        self.lidar_stamp=100.;self.requested=(.2,0.);self.output=(.2,0.)
        self.surface=distance;self.commands=[];self.release_at=None
        self.publisher=SimpleNamespace(get_subscription_count=lambda:1,publish=self.publish)
        self.turn=TurnPulse(self.settings)
    def clock(self):return 100.
    def person(self):return 100.,0.
    def sensors_ready(self):pass
    def distance(self,predicted):return self.surface
    def publish(self,msg):self.commands.append((msg.linear.x,msg.angular.z))
    def zero(self):
        self.output=(0.,0.)
        if self.publisher is not None:self.commands.append((0.,0.))


class PersonStopTests(unittest.TestCase):
    def test_one_metre_settings_accepted_by_reference_validator(self):
        settings=ApproachSettings()
        self.assertEqual(settings.stop_distance_m,1.)
        target=VisualTarget(SimpleNamespace(),settings.reference_distance_m,settings.stop_distance_m)
        self.assertEqual(target.stop_distance,1.)

    def test_just_above_one_metre_can_still_approach(self):
        for distance in (1.25,1.10,1.001):
            robot=Fixture(distance);robot.control()
            self.assertEqual(robot.state,'approaching')
            self.assertEqual(robot.commands[-1],(.2,0.))

    def test_boundary_and_shorter_ranges_stop_without_alignment_or_reverse(self):
        for distance in (1.,.999,.95,.90):
            robot=Fixture(distance);robot.control()
            self.assertEqual(robot.state,'arrived')
            self.assertFalse(robot.armed)
            self.assertFalse(robot.motion_active)
            self.assertEqual(robot.commands,[(0.,0.)])
            self.assertEqual(robot.requested,(0.,0.))

    def test_distance_fluctuation_after_stopping_does_not_restart(self):
        robot=Fixture(.98);robot.control()
        for distance in (.96,1.03,1.10,1.20):
            robot.surface=distance;robot.control()
        self.assertEqual(robot.state,'arrived')
        self.assertTrue(all(command==(0.,0.) for command in robot.commands))

    def test_preview_at_stop_distance_does_not_create_motion(self):
        robot=Fixture(.99);robot.motion_active=False;robot.publisher=None;robot.control()
        self.assertEqual(robot.state,'at_standoff')
        self.assertFalse(robot.armed)
        self.assertEqual(robot.output,(0.,0.))
        self.assertEqual(robot.commands,[])

    def test_output_and_time_limits_unchanged(self):
        settings=ApproachSettings()
        self.assertEqual((settings.linear_mps,settings.angular_rps,settings.max_duration_s),(.20,.50,3.))
        robot=Fixture(1.3);robot.started=time.monotonic()-3.1;robot.control()
        self.assertEqual(robot.state,'timeout')
        self.assertEqual(robot.commands,[(0.,0.)])

    def test_lower_or_nonfinite_stop_setting_rejected(self):
        for value in (.99,.5,math.nan,math.inf,True):
            with self.assertRaises(ValueError):replace(ApproachSettings(),stop_distance_m=value)
            with self.assertRaises(ValueError):VisualTarget(SimpleNamespace(),1.5,value)

    def test_existing_visual_only_default_kept(self):
        # Older alternate modes retain their existing default. The current
        # camera/LiDAR controller explicitly passes the new 1.0 m setting.
        self.assertEqual(VisualTarget(SimpleNamespace()).stop_distance,1.25)


if __name__=='__main__':unittest.main(verbosity=2)
