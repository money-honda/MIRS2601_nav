"""ROS message types, but no ROS initialization, network, Node or motor outputs."""
from pathlib import Path
import sys
import unittest
import math
import time
from types import SimpleNamespace as NS
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.path.append(str(Path(__file__).resolve().parent.parent/'person_approach'))
from geometry_msgs.msg import Twist
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import LaserScan
from camera_navigation import CappedPublisher, CameraApproachNavigation as PersonNavigation
from person_approach.person_target import CameraTarget, Configuration, TargetTracker
from person_approach.synthetic_scene import camera_packet,laser_ranges


class Capture:
    def __init__(self): self.samples = []
    def publish(self, message): self.samples.append((message.linear.x, message.angular.z))
    def get_subscription_count(self): return 1


class Tests(unittest.TestCase):
    def test_cap_does_not_amplify_small_commands_or_allow_reverse(self):
        capture = Capture(); publisher = CappedPublisher(capture, .1)
        for requested, expected in ((.3, .1), (.03, .03), (0., 0.), (-.1, 0.)):
            message = Twist(); message.linear.x = requested
            publisher.publish(message)
            self.assertEqual(capture.samples[-1][0], expected)

    def test_output_revalidates_target_after_slow_planning(self):
        capture = Capture()
        def expired(): raise ValueError('camera_stale')
        publisher = CappedPublisher(capture, .1, expired)
        message = Twist(); message.linear.x = .1
        with self.assertRaises(ValueError): publisher.publish(message)
        self.assertEqual(capture.samples, [])
        publisher.publish(Twist())
        self.assertEqual(capture.samples, [(0., 0.)])

    def test_nonfinite_command_never_becomes_forward_speed(self):
        capture = Capture(); publisher = CappedPublisher(capture, .1)
        for value in (float('nan'), float('inf')):
            message = Twist(); message.linear.x = value
            with self.assertRaises(ValueError): publisher.publish(message)
        self.assertEqual(capture.samples, [])

    def test_unmeasured_calibration_is_rejected_before_node_initialization(self):
        with self.assertRaisesRegex(ValueError, 'calibration'):
            PersonNavigation(Configuration(), enable_motion=True)

    def test_last_moment_target_check_rejects_id_change(self):
        config = Configuration(); tracker = TargetTracker(config); tracker.arm()
        tracker.locked_id = '7'; tracker.source = 'synthetic-camera'
        context = NS(tracker=tracker, camera_target=CameraTarget.parse(camera_packet(100., config, person_id='99')),
                     person_config=config, get_clock=lambda:NS(now=lambda:NS(nanoseconds=100000000000)))
        with self.assertRaisesRegex(ValueError, 'changed'):
            PersonNavigation.validate_motion_target(context)

    def test_scan_matches_image_capture_instead_of_latest_scan(self):
        config=Configuration()
        camera=CameraTarget.parse(camera_packet(100.,config))
        queue=[]
        for stamp in (99.90,100.02,100.14):
            scan=LaserScan();scan.header.stamp.sec=int(stamp);scan.header.stamp.nanosec=round((stamp-int(stamp))*1e9)
            scan.header.frame_id='laser';scan.angle_min=-math.pi;scan.angle_increment=2*math.pi/1080
            scan.range_min=.05;scan.range_max=20.;scan.ranges=laser_ranges()
            queue.append((scan,time.monotonic()))
        looked_up=[]
        def lookup(parent,child,when):
            looked_up.append(when.nanoseconds)
            tf=TransformStamped();tf.transform.rotation.w=1.;return tf
        context=NS(camera_target=camera,person_config=config,scan_queue=queue,
                   buffer=NS(lookup_transform=lookup),get_clock=lambda:NS(now=lambda:NS(nanoseconds=100150000000)))
        legs,stamp,pose=PersonNavigation.paired_observation(context)
        self.assertAlmostEqual(stamp,100.02);self.assertEqual(len(legs),2)
        self.assertEqual(looked_up,[100020000000,100020000000])

    def test_enabling_unmeasured_calibration_does_not_create_a_publisher(self):
        context=NS(person_config=Configuration(),enable_motion=False,publisher=None)
        reply=NS(success=None,message=None)
        PersonNavigation.on_enable_motion(context,None,reply)
        self.assertFalse(reply.success);self.assertFalse(context.enable_motion);self.assertIsNone(context.publisher)


if __name__ == '__main__': unittest.main()

