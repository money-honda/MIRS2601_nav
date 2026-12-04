"""Boundary cases using the installed geometry and the actual LiDAR stop checks."""
import importlib.util
import math
import sys
import unittest
from pathlib import Path


tools = Path(sys.argv.pop(1)).resolve() if len(sys.argv) > 1 else Path(__file__).parent
candidate = Path(sys.argv.pop(1)).resolve() if len(sys.argv) > 1 else tools / 'robot_geometry.py'
sys.path.insert(0, str(tools))
spec = importlib.util.spec_from_file_location('robot_geometry', candidate)
geometry = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = geometry
spec.loader.exec_module(geometry)

from front_obstacle_logic import front_clear


class ClearanceTests(unittest.TestCase):
    def test_configured_body_and_minimum_radius(self):
        self.assertAlmostEqual(geometry.GEOMETRY.other_limit,
                               max(.60, geometry.GEOMETRY.cylinder_radius + .30))
        self.assertAlmostEqual(geometry.obstacle_stop_radius(.375), .675)
        self.assertAlmostEqual(geometry.obstacle_stop_radius(.25), .60)
        self.assertAlmostEqual(geometry.obstacle_stop_radius(.50), .80)

    def test_all_angles_inclusive_boundary(self):
        limit = geometry.GEOMETRY.other_limit
        for angle in (0., math.pi/4, math.pi/2, math.pi, -math.pi/2):
            for radius in (.60, limit - .001, limit):
                point = (radius * math.cos(angle), radius * math.sin(angle))
                with self.subTest(angle=angle, radius=radius):
                    self.assertFalse(geometry.motion_clear([point], 0., .4)[0])
            point = ((limit + .001)*math.cos(angle), (limit + .001)*math.sin(angle))
            self.assertTrue(geometry.motion_clear([point], 0., .4)[0])

    def test_lidar_pose_converts_ranges_to_body_center(self):
        pose = {'x': .005, 'y': 0., 'a': 0.}
        for index in (0, 90, 180, 270):
            beam = index * math.pi / 180
            for offset, expected_clear in ((-.001, False), (0., False), (.001, True)):
                radius = geometry.GEOMETRY.other_limit + offset
                projection = pose['x'] * math.cos(beam)
                range_on_ray = -projection + math.sqrt(projection**2 + radius**2 - pose['x']**2)
                ranges = [6.] * 360
                ranges[index] = range_on_ray
                with self.subTest(angle=index, offset=offset):
                    self.assertEqual(front_clear(ranges, 0., math.pi/180, .05, 10., pose)[0], expected_clear)


if __name__ == '__main__':
    unittest.main()
