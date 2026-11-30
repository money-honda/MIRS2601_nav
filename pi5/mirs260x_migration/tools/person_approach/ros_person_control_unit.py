"""ROS message types, but no ROS initialization, network, Node or motor outputs."""
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace as NS
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from geometry_msgs.msg import Twist
from person_navigation import CappedPublisher, PersonNavigation
from person_target import CameraTarget, Configuration, TargetTracker
from synthetic_scene import camera_packet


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


if __name__ == '__main__': unittest.main()
