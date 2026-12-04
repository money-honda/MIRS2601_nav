"""Input-fault tests for the real ROS callback; no ROS init or publishers."""
from pathlib import Path
from types import SimpleNamespace as NS
import math
import unittest
from sensor_msgs.msg import LaserScan
from scan_self_filter import ScanSelfFilter
from self_filter_model import load_model


class Fake:
    def __init__(self):
        self.model=load_model(Path(__file__).with_name('self_filter_config.json'))
        self.count_publishers=lambda topic:1
        self.get_clock=lambda:NS(now=lambda:NS(nanoseconds=100_000_000_000))
        self.sent=[];self.output=NS(publish=self.sent.append)
        self.at=0.;self.published=0;self.reason='waiting';self.indices=[];self.counts={};self.stamp=None


class Tests(unittest.TestCase):
    def sample(self):
        s=LaserScan();s.header.frame_id='laser';s.header.stamp.sec=100
        s.angle_min=-math.pi;s.angle_increment=2*math.pi/1080;s.angle_max=s.angle_min+1079*s.angle_increment
        s.range_min=.05;s.range_max=12.;s.ranges=[6.]*1080
        return s

    def reject(self, robot, scan, reason):
        ScanSelfFilter.on_scan(robot,scan)
        self.assertEqual(robot.sent,[]);self.assertEqual(robot.reason,reason)

    def test_multiple_raw_sources_never_pass_through(self):
        r=Fake();r.count_publishers=lambda topic:2
        self.reject(r,self.sample(),'raw_scan_source_count')

    def test_wrong_laser_frame_never_passes_through(self):
        s=self.sample();s.header.frame_id='another_sensor'
        self.reject(Fake(),s,'laser_frame_mismatch')

    def test_stale_raw_scan_never_passes_through(self):
        s=self.sample();s.header.stamp.sec=99
        self.reject(Fake(),s,'raw_scan_stale_or_clock_error')

    def test_future_raw_scan_never_passes_through(self):
        s=self.sample();s.header.stamp.sec=101
        self.reject(Fake(),s,'raw_scan_stale_or_clock_error')

    def test_invalid_scan_size_never_passes_through(self):
        s=self.sample();s.ranges=[1.]*8
        self.reject(Fake(),s,'Invalid scan length')

    def test_source_message_is_not_mutated(self):
        r=Fake();s=self.sample();before=list(s.ranges)
        ScanSelfFilter.on_scan(r,s)
        self.assertEqual(list(s.ranges),before);self.assertEqual(r.published,1)
        self.assertIsNot(r.sent[0],s);self.assertEqual(r.sent[0].header,s.header)


if __name__=='__main__':unittest.main()
