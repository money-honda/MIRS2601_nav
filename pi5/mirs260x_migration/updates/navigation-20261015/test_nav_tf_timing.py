"""Timestamp regression tests; imports ROS types but creates no ROS participants."""
import math,unittest
from collections import deque
from types import SimpleNamespace as NS
from unittest.mock import patch
from builtin_interfaces.msg import Time as TimeMsg
from tf2_ros import ExtrapolationException
import pin_navigation as implementation
from pin_navigation import PinNavigation,TransformPending
from test_navigation_simulation import SimNavigation


def scan(nanoseconds):
    return NS(header=NS(frame_id='laser',stamp=TimeMsg(sec=nanoseconds//10**9,nanosec=nanoseconds%10**9)))


class DelayedBuffer:
    def __init__(self,latest):self.latest=latest;self.calls=[]
    def lookup_transform(self,target,source,stamp):
        self.calls.append((target,source,stamp.nanoseconds))
        if stamp.nanoseconds>self.latest:raise ExtrapolationException('Lookup would require extrapolation into the future')
        t=stamp.nanoseconds or self.latest
        return NS(header=NS(stamp=TimeMsg(sec=t//10**9,nanosec=t%10**9)),transform=NS(translation=NS(x=0.,y=0.),rotation=NS(x=0.,y=0.,z=0.,w=1.)))


class Capture(PinNavigation):
    def __init__(self,latest,clock):
        self.buffer=DelayedBuffer(latest);self.scan_queue=deque(maxlen=12);self.clock=clock
    def get_clock(self):return NS(now=lambda:NS(nanoseconds=self.clock))


class PendingRobot(SimNavigation):
    def __init__(self):
        super().__init__(obstacle=False);self.pending=True;self.started=98.
    def ready(self):
        if self.pending:raise TransformPending('waiting for timestamp')
        return super().ready()


class TimingTests(unittest.TestCase):
    def test_user_reported_sub_millisecond_gap_uses_previous_scan(self):
        requested=1792053168658608000;latest=1792053168657736000
        node=Capture(latest,requested+20000000)
        previous=scan(requested-100000000);current=scan(requested)
        node.scan_queue.extend([(previous,99.9),(current,100.)])
        with patch.object(implementation.time,'monotonic',return_value=100.):selected,stamp,_,_=node.synchronized_scan()
        self.assertIs(selected,previous)
        self.assertEqual(node.buffer.calls[-1][2],requested-100000000)
        self.assertEqual(node.buffer.calls[-2][2],requested-100000000)
        node.buffer.latest=requested
        with patch.object(implementation.time,'monotonic',return_value=100.02):selected,_,_,_=node.synchronized_scan()
        self.assertIs(selected,current)

    def test_missing_transform_is_pending_not_latest_time_substitution(self):
        node=Capture(10**9,2*10**9);node.scan_queue.append((scan(2*10**9),100.))
        with patch.object(implementation.time,'monotonic',return_value=100.),self.assertRaises(TransformPending):node.synchronized_scan()
        self.assertNotIn(0,[time for _,_,time in node.buffer.calls])

    def test_old_scans_cannot_be_reused(self):
        node=Capture(3*10**9,3*10**9);node.scan_queue.append((scan(2*10**9),99.))
        with patch.object(implementation.time,'monotonic',return_value=100.),self.assertRaises(TransformPending):node.synchronized_scan()

    def test_brief_pending_stops_then_resumes_same_goal(self):
        robot=PendingRobot();robot.publisher.v=.1;run=robot.run_id
        with patch.object(implementation.time,'monotonic',return_value=100.):robot.control()
        self.assertEqual(robot.publisher.v,0.);self.assertEqual(robot.state,'waiting_transform');self.assertTrue(robot.active())
        self.assertEqual(robot.run_id,run)
        robot.now=100.1;robot.heartbeat_at=100.1;robot.pending=False
        with patch.object(implementation.time,'monotonic',return_value=100.1):robot.control()
        self.assertEqual(robot.state,'moving');self.assertGreater(robot.publisher.v,0.)
        self.assertEqual(robot.run_id,run)

    def test_persistent_pending_ends_with_zero(self):
        robot=PendingRobot()
        with patch.object(implementation.time,'monotonic',return_value=100.):robot.control()
        robot.heartbeat_at=100.6
        with patch.object(implementation.time,'monotonic',return_value=100.6),self.assertRaisesRegex(ValueError,'位置情報が届かない'):robot.control()
        self.assertEqual(robot.publisher.v,0.)

    def test_heartbeat_fault_has_priority_over_transform_wait(self):
        robot=PendingRobot()
        with patch.object(implementation.time,'monotonic',return_value=103.),self.assertRaisesRegex(ValueError,'接続'):robot.control()

    def test_processed_localization_freshness_is_separate_from_tf(self):
        node=Capture(10**9,3*10**9);node.slam_pose_stamp=TimeMsg(sec=2,nanosec=0);node.slam_pose_at=99.
        with patch.object(implementation.time,'monotonic',return_value=100.):node.localization_ready()
        node.clock=5*10**9
        with patch.object(implementation.time,'monotonic',return_value=100.),self.assertRaises(TransformPending):node.localization_ready()
        node.clock=3*10**9
        with patch.object(implementation.time,'monotonic',return_value=102.),self.assertRaises(TransformPending):node.localization_ready()

    def test_stale_current_tf_waits_but_future_clock_is_a_fault(self):
        node=Capture(10**9,2*10**9)
        with self.assertRaises(TransformPending):node.pose_now()
        class FutureBuffer:
            def lookup_transform(self,*args):
                t=DelayedBuffer(10**9).lookup_transform('map','base_link',NS(nanoseconds=0))
                t.header=NS(stamp=TimeMsg(sec=3,nanosec=0));return t
        node.buffer=FutureBuffer()
        with self.assertRaisesRegex(ValueError,'進んでいる'):node.pose_now()


if __name__=='__main__':unittest.main()
