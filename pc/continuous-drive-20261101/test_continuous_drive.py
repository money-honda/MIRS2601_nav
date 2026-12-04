"""Gateway prediction permissions and mandatory post-stop localization."""
import sys,unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
HERE=Path(__file__).resolve().parent
sys.path.insert(0,'/home/mirs2601/mirs260x_migration/tools');sys.path.insert(0,str(HERE/'candidate/tools'))
import pin_navigation as nav

class Publisher:
    def __init__(self):self.commands=[]
    def publish(self,msg):self.commands.append((msg.linear.x,msg.angular.z))

class ContinuousTests(unittest.TestCase):
    def node(self):
        n=object.__new__(nav.PinNavigation);n.publisher=Publisher();n.last_command_nonzero=False
        n.mapping_stop_ns=n.mapping_wait_at=n.segment_started=n.motion_anchor_ns=None
        n.distance_scale=1.;n.slam_pose_at=10.;n.slam_pose_stamp=NS(sec=10,nanosec=0)
        n.localized_pose={'x':0.,'y':0.,'a':0.};n.mapping_status={'moving':False,'last_published_scan_ns':0}
        n.get_clock=lambda:NS(now=lambda:NS(nanoseconds=int(self.now*1e9)))
        n.sensor_ready=lambda:None;n.ready=lambda:dict(n.localized_pose)
        return n
    def test_no_periodic_stop_even_after_old_time_and_stall_thresholds(self):
        self.now=10.;n=self.node();cmd=nav.Twist();cmd.linear.x=.1
        with patch.object(nav.time,'monotonic',side_effect=lambda:self.now):
            n.publish_motion(cmd)
            for t in (10.8,13.,19.,100.):
                self.now=t;self.assertFalse(n.wait_stopped_alignment(t))
                self.assertTrue(n.last_command_nonzero);self.assertIsNone(n.mapping_stop_ns)
        self.assertEqual(n.publisher.commands,[(.1,0.)])
    def test_old_slam_allowed_only_during_anchored_prediction(self):
        self.now=100.;n=self.node()
        with patch.object(nav.time,'monotonic',side_effect=lambda:self.now):
            with self.assertRaises(nav.TransformPending):n.localization_ready()
            with self.assertRaises(nav.TransformPending):n.localization_ready(True)
            n.segment_started=20.;n.last_command_nonzero=True;n.motion_anchor_ns=10000000000
            n.localization_ready(True)
            n.mapping_stop_ns=99000000000
            with self.assertRaises(nav.TransformPending):n.localization_ready(True)
    def test_fresh_sensor_checks_still_run_for_prediction(self):
        self.now=100.;n=self.node()
        n.sensor_ready=lambda:(_ for _ in ()).throw(ValueError('stale live LiDAR'))
        with self.assertRaises(ValueError):nav.PinNavigation.ready(n,allow_prediction=True)
    def test_stop_clears_anchor_and_requires_post_stop_measurement(self):
        self.now=10.;n=self.node();cmd=nav.Twist();cmd.linear.x=.1
        with patch.object(nav.time,'monotonic',side_effect=lambda:self.now):
            n.publish_motion(cmd);self.now=20.;n.zero();barrier=n.mapping_stop_ns
            self.assertIsNone(n.motion_anchor_ns);self.now=21.
            self.assertTrue(n.wait_stopped_alignment(21.));self.assertEqual(n.mapping_stop_ns,barrier)
            n.mapping_status['last_published_scan_ns']=21000000000;n.slam_pose_stamp=NS(sec=21,nanosec=0)
            self.assertTrue(n.wait_stopped_alignment(21.));self.assertIsNone(n.mapping_stop_ns)
            self.assertEqual(n.publisher.commands[-1],(0.,0.))
    def test_optional_old_segment_mode_and_alignment_timeout(self):
        self.now=10.;n=self.node();cmd=nav.Twist();cmd.linear.x=.1
        with patch.object(nav.time,'monotonic',side_effect=lambda:self.now),patch.object(nav,'CONTINUOUS_LINEAR_DRIVE',False):
            n.publish_motion(cmd);self.now=11.;self.assertTrue(n.wait_stopped_alignment(11.))
            self.now=18.
            with self.assertRaises(ValueError):n.wait_stopped_alignment(18.)
            self.assertEqual(n.publisher.commands[-1],(0.,0.))
    def test_cancel_keeps_zero_and_invalidates_lease(self):
        self.now=10.;n=self.node();n.rotation=None;n.turn=nav.StagedTurn();n.run_id='run';n.lease='lease';n.plan={}
        n.last_command_nonzero=True;n.segment_started=9.;n.motion_anchor_ns=9000000000
        with patch.object(nav.time,'monotonic',side_effect=lambda:self.now):n.dispatch('stop',{})
        self.assertEqual(n.publisher.commands[-1],(0.,0.));self.assertIsNone(n.lease);self.assertFalse(n.active())

if __name__=='__main__':unittest.main(verbosity=2)
