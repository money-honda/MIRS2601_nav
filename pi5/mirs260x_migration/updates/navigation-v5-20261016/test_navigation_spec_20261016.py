"""Operational limits and the actual controller's 120-second stationary watchdog."""
import math,unittest
from unittest.mock import patch
import pin_navigation as implementation
from test_navigation_simulation import SimNavigation
from pin_nav_core import follow,choose_direction
from navigation_policy import (MIN_LINEAR_SPEED,MAX_LINEAR_SPEED,REVERSE_DISTANCE,
                               STALL_TIMEOUT,guarded_linear)
from test_navigation_cruise import scan


class SpecTests(unittest.TestCase):
    def frozen(self):
        robot=SimNavigation(obstacle=False);robot.started=98.;robot.progress_at=100.
        return robot

    def control_at(self,robot,now):
        robot.now=now;robot.heartbeat_at=now
        with patch.object(implementation.time,'monotonic',return_value=now):robot.control()

    def test_stationary_output_does_not_count_as_motion_and_stops_at_120(self):
        robot=self.frozen()
        self.control_at(robot,219.9)
        self.assertTrue(robot.active());self.assertGreater(robot.publisher.v,0.)
        self.control_at(robot,220.)
        self.assertEqual(robot.state,'error');self.assertIn('強制停止',robot.message)
        self.assertEqual(robot.publisher.v,0.);self.assertEqual(robot.publisher.w,0.)
        self.assertFalse(robot.active());self.assertIsNone(robot.run_id);self.assertIsNone(robot.lease)
        self.control_at(robot,221.)
        self.assertEqual(robot.publisher.v,0.)
        with self.assertRaises(ValueError):robot.dispatch('heartbeat',{'run_id':'sim','lease':'sim','seq':1})

    def test_obstacle_path_replan_and_reason_changes_do_not_extend_deadline(self):
        robot=self.frozen()
        robot.motion_allowed=lambda *args:(False,'blocked')
        with patch.object(implementation,'avoidance_path',side_effect=ValueError('no detour')):
            self.control_at(robot,150.)
        self.assertEqual(robot.state,'waiting_obstacle');self.assertEqual(robot.progress_at,100.)
        robot.motion_allowed=lambda *args:(True,'clear')
        with patch.object(implementation,'follow',side_effect=ValueError('path blocked')):
            self.control_at(robot,190.)
        self.assertEqual(robot.state,'waiting_path');self.assertEqual(robot.progress_at,100.)
        self.control_at(robot,219.9)
        self.assertTrue(robot.active());self.assertEqual(robot.progress_at,100.)
        self.control_at(robot,220.)
        self.assertFalse(robot.active());self.assertEqual(robot.publisher.v,0.)

    def test_confirmed_physical_motion_resets_the_deadline(self):
        robot=self.frozen();robot.x=.06
        self.control_at(robot,219.)
        self.assertEqual(robot.progress_at,219.)
        self.control_at(robot,338.9);self.assertTrue(robot.active())
        self.control_at(robot,339.);self.assertFalse(robot.active())

    def test_encoder_tf_drift_does_not_reset_slam_stationary_clock(self):
        robot=self.frozen();robot.localized_pose={'x':0.,'y':0.,'a':0.}
        robot.x=.06;self.control_at(robot,150.)
        robot.x=.12;self.control_at(robot,219.9)
        self.assertEqual(robot.progress_at,100.)
        self.control_at(robot,220.)
        self.assertFalse(robot.active());self.assertIn('強制停止',robot.message)

    def test_reverse_budget_does_not_accumulate_waiting_tf_jitter(self):
        robot=self.frozen();robot.goal=[-.3,0.];robot.path=[[0.,0.],robot.goal]
        robot.travel_direction=-1;robot.reverse_travelled=0.
        robot.localized_pose={'x':0.,'y':0.,'a':0.};robot.previous_confirmed_pose=dict(robot.localized_pose)
        for index in range(12):
            robot.x=.06 if index%2 else 0.
            self.control_at(robot,101.+index)
        self.assertEqual(robot.reverse_travelled,0.);self.assertTrue(robot.active())

    def test_slow_avoidance_keeps_zero_until_fresh_observations_next_tick(self):
        robot=self.frozen();robot.obstacle=True;clock=[100.];outputs=[]
        publish=robot.publisher.publish
        def capture(msg):
            outputs.append((msg.linear.x,msg.angular.z));publish(msg)
        robot.publisher.publish=capture
        def slow_avoidance(pose,goal,*args,**kwargs):
            clock[0]+=.3
            return [[pose['x'],pose['y']],[pose['x'],pose['y']+1.],list(goal)]
        with patch.object(implementation.time,'monotonic',side_effect=lambda:clock[0]), \
                patch.object(implementation,'route_obstacle',return_value=True), \
                patch.object(implementation,'avoidance_path',side_effect=slow_avoidance) as search:
            robot.control()
        self.assertEqual(search.call_count,1)
        self.assertTrue(outputs);self.assertTrue(all(v==0. and w==0. for v,w in outputs))
        self.assertEqual(robot.state,'waiting_observation');self.assertTrue(robot.active())
        self.assertEqual(robot.run_id,'sim')
        robot.obstacle=False
        self.control_at(robot,100.4)
        self.assertEqual(robot.state,'moving');self.assertGreater(robot.publisher.v,0.)

    def test_moving_more_than_250_seconds_is_not_old_three_minute_timeout(self):
        robot=self.frozen();robot.goal=[3.5,0.];robot.path=[[0.,0.],robot.goal]
        for index in range(1,27):
            robot.x=.06*index;self.control_at(robot,100.+index*10)
            self.assertTrue(robot.active(),robot.message)
        self.assertGreater(robot.now-robot.started,250.)

    def test_running_targets_stay_in_range_but_stops_and_ramp_remain_zero_safe(self):
        class Clear:
            def segment(self,a,b):return True
        p={'x':0.,'y':0.,'a':0.}
        for distance in (.051,.10,.3,1.,25.):
            v,w,_,_=follow(p,[[0.,0.],[distance,0.]],1,Clear(),MAX_LINEAR_SPEED,1,.05)
            self.assertGreaterEqual(v,MIN_LINEAR_SPEED);self.assertLessEqual(v,MAX_LINEAR_SPEED)
        self.assertEqual(follow(p,[[0.,0.],[.03,0.]],1,Clear(),.3,1,.05)[0],0.)
        self.assertEqual(follow(p,[[0.,0.],[0.,1.]],1,Clear(),.3)[0],0.)
        self.assertEqual(guarded_linear(.03,0.,scan()),.03,'Guard must not amplify a small external command')
        self.assertEqual(guarded_linear(0.,0.,scan()),0.)
        self.assertEqual(guarded_linear(-1.,0.,scan()),-.1)

    def test_reverse_half_metre_boundary_is_frozen_at_start(self):
        p={'x':0.,'y':0.,'a':0.}
        self.assertEqual(REVERSE_DISTANCE,.5)
        for distance in (.499,.5):self.assertEqual(choose_direction(p,[[0.,0.],[-distance,0.]]),-1)
        for distance in (.500001,.6,25.):self.assertEqual(choose_direction(p,[[0.,0.],[-distance,0.]]),1)


if __name__=='__main__':unittest.main()
