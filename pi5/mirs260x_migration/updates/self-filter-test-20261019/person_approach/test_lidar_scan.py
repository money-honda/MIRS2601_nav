import math
import unittest

from lidar_person_tracker import LidarConfiguration, LidarPersonTracker
from person_target import leg_centres
from synthetic_scene import laser_ranges


class MergedLegScanTests(unittest.TestCase):
    def recorded_seam_legs(self, split=True, yaw=math.pi):
        # 21 anonymized range samples from the actual oversized front cluster.
        # The two silhouettes overlap in bearing but have a 9cm depth gap.
        ranges = [math.inf]*1080
        for i, value in enumerate((2.654, 2.654, 2.654, 2.634, 2.615, 2.604,
                                   2.606, 2.606, 2.618, 2.632, 2.642, 2.644), 1068):
            ranges[i] = value
        for i, value in enumerate((2.737, 2.737, 2.737, 2.724, 2.724, 2.714,
                                   2.702, 2.685, 2.676), 1):
            ranges[i] = value
        return leg_centres(ranges, -3.1415927410125732, .005823156330734491,
                           .05, 20., (0., 0., yaw), split_merged_legs=split)

    def scan_legs(self, circles=(), yaw=0., split=True):
        ranges = laser_ranges(people=(), pose=(0., 0., yaw), extra_circles=circles)
        return leg_centres(ranges, -math.pi, 2*math.pi/len(ranges), .05, 20.,
                           (0., 0., yaw), split_merged_legs=split)

    def test_close_legs_with_visible_gap_survive_oversize_cluster_rejection(self):
        self.assertEqual(self.recorded_seam_legs(split=False), [])
        result = self.recorded_seam_legs()
        self.assertEqual(len(result), 2)
        self.assertTrue(all(2.5 < p[0] < 2.8 for p in result))
        self.assertTrue(.12 < math.dist(*result) < .30)

    def test_visible_gap_across_full_scan_seam(self):
        result = self.recorded_seam_legs(yaw=math.pi/2)
        self.assertEqual(len(result), 2)
        self.assertTrue(all(-2.8 < p[1] < -2.5 for p in result))

    def test_straight_walls_remain_rejected(self):
        self.assertEqual(self.scan_legs(), [])

    def test_single_broad_solid_object_does_not_become_two_legs(self):
        self.assertEqual(self.scan_legs(((2.6, 0., .22),)), [])

    def test_three_visible_legs_do_not_invent_unique_target(self):
        circles = tuple((2.6, y, .07) for y in (-.24, 0., .24))
        self.assertEqual(self.scan_legs(circles), self.scan_legs(circles, split=False))
        self.assertEqual(len(self.scan_legs(circles)), 3)
        tracker = LidarPersonTracker(LidarConfiguration()); tracker.arm()
        for i in range(20):
            legs = self.scan_legs(tuple((x, y+i*.015, radius) for x, y, radius in circles))
            result = tracker.update(legs, 100.+i*.1, (0., 0., 0.), 100.+i*.1)
        self.assertIsNone(tracker.track_id)
        self.assertIsNone(result['goal'])

    def test_static_close_pair_still_needs_independent_movement(self):
        legs = self.recorded_seam_legs()
        tracker = LidarPersonTracker(LidarConfiguration()); tracker.arm()
        for i in range(40):
            result = tracker.update(legs, 100.+i*.1, (0., 0., 0.), 100.+i*.1)
        self.assertIsNone(tracker.track_id)
        self.assertIsNone(result['goal'])


if __name__ == '__main__':
    unittest.main()
