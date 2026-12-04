"""Real navigation methods, no node initialization or hardware."""
import sys,unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
HERE=Path(__file__).resolve().parent
sys.path.insert(0,'/home/mirs2601/mirs260x_migration/tools')
sys.path.insert(0,str(HERE/'candidate/tools'))
import pin_navigation as nav
from timed_rotation import TimedRotation

class Publisher:
    def __init__(self):self.commands=[]
    def publish(self,msg):self.commands.append((msg.linear.x,msg.angular.z))

class PauseTests(unittest.TestCase):
    def node(self):
        n=object.__new__(nav.PinNavigation);n.publisher=Publisher();n.last_command_nonzero=False
        n.mapping_stop_ns=n.mapping_wait_at=n.segment_started=None;n.distance_scale=1.
        n.get_clock=lambda:NS(now=lambda:NS(nanoseconds=int(self.now*1e9)))
        n.sensor_ready=lambda:None;n.mapping_status={'moving':False,'last_published_scan_ns':0}
        n.slam_pose_stamp=NS(sec=0,nanosec=0);n.localized_pose={'x':0.,'y':0.,'a':0.}
        n.ready=lambda:dict(n.localized_pose)
        return n
    def test_segment_stop_only_resumes_after_new_pose(self):
        self.now=10.;n=self.node();cmd=nav.Twist();cmd.linear.x=.1
        with patch.object(nav.time,'monotonic',side_effect=lambda:self.now):
            n.publish_motion(cmd);self.now=10.8
            self.assertTrue(n.wait_stopped_alignment(self.now))
            self.assertEqual(n.publisher.commands[-1],(0,0));barrier=n.mapping_stop_ns
            self.now=11.4;n.slam_pose_stamp=NS(sec=10,nanosec=700000000)
            self.assertTrue(n.wait_stopped_alignment(self.now));self.assertEqual(n.mapping_stop_ns,barrier)
            n.mapping_status['last_published_scan_ns']=11400000000;n.slam_pose_stamp=NS(sec=11,nanosec=400000000)
            self.assertTrue(n.wait_stopped_alignment(self.now));self.assertIsNone(n.mapping_stop_ns)
            self.assertFalse(n.wait_stopped_alignment(self.now));self.assertEqual(n.publisher.commands[-1],(0,0))
    def test_no_old_restamped_tf_and_no_repeated_zero_barrier(self):
        self.now=1.;n=self.node();cmd=nav.Twist();cmd.angular.z=-1
        with patch.object(nav.time,'monotonic',side_effect=lambda:self.now):
            n.publish_motion(cmd);self.now=2.;n.zero();stop=n.mapping_stop_ns
            self.now=3.;n.zero();self.assertEqual(n.mapping_stop_ns,stop)
            n.mapping_status['last_published_scan_ns']=3000000000
            self.assertTrue(n.wait_stopped_alignment(3.));self.assertEqual(n.mapping_stop_ns,stop)
    def test_alignment_failure_stays_zero(self):
        self.now=10.;n=self.node();n.last_command_nonzero=True
        with patch.object(nav.time,'monotonic',side_effect=lambda:self.now):
            n.zero();n.ready=lambda:(_ for _ in ()).throw(nav.TransformPending())
            self.now=12.;self.assertTrue(n.wait_stopped_alignment(12.))
            self.now=17.
            with self.assertRaises(ValueError):n.wait_stopped_alignment(17.)
            self.assertEqual(n.publisher.commands[-1],(0,0))
    def test_disagreeing_pose_cannot_resume(self):
        self.now=10.;n=self.node();n.last_command_nonzero=True
        with patch.object(nav.time,'monotonic',side_effect=lambda:self.now):
            n.zero();self.now=11.;n.mapping_status['last_published_scan_ns']=11000000000
            n.slam_pose_stamp=NS(sec=11,nanosec=0);n.ready=lambda:{'x':1.,'y':0.,'a':0.}
            self.assertTrue(n.wait_stopped_alignment(11.));self.assertIsNotNone(n.mapping_stop_ns)
    def test_dedicated_full_turn_keeps_its_calibrated_duration(self):
        self.now=10.;n=self.node();n.active=lambda:True;n.started=9.;n.heartbeat_at=10.;n.seq=1
        n.count_publishers=lambda _:1;n.publisher.get_subscription_count=lambda:1
        n.turn_scan_ready=lambda:NS(allows=lambda *args:(True,'clear'))
        n.rotation=TimedRotation(-360,1.);n.turn=nav.StagedTurn();n.finish_at=None
        with patch.object(nav.time,'monotonic',side_effect=lambda:self.now):
            for i in range(67):
                self.now=10.+i*.1;n.heartbeat_at=self.now;n.control()
        self.assertEqual(n.state,'rotation_complete');self.assertEqual(n.publisher.commands[-1],(0.,0.))
        self.assertTrue(all(v==0. and w in (-1.,0.) for v,w in n.publisher.commands))
        self.assertIsNone(n.lease)

if __name__=='__main__':unittest.main(verbosity=2)
