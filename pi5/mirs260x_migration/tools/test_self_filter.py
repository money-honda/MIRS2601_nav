import copy
import json
import math
import os
from pathlib import Path
import unittest
from unittest.mock import patch
from self_filter_model import SelfFilterModel, active_model
from live_scan_safety import LiveScan
from robot_geometry import motion_clear

ROOT = Path(__file__).resolve().parent
PROFILE = ROOT/'self_filter_config.json'
DATA = json.loads(PROFILE.read_text())


class SelfFilterTests(unittest.TestCase):
    def setUp(self):
        self.model = SelfFilterModel(DATA)

    def room_scan(self):
        values = []
        lx, ly, yaw = self.model.laser
        for i in range(1080):
            a = yaw-math.pi+i*2*math.pi/1080
            direction = (math.cos(a), math.sin(a))
            hits = [p.ray_entry((lx, ly), direction, 0.) for p in self.model.posts]
            hits = [v for v in hits if v is not None]
            values.append(min(hits, default=6.))
        return values

    def live(self, values, enabled=True, pose=None):
        with patch.dict(os.environ, {'MIRS_SELF_FILTER_CONFIG':str(PROFILE if enabled else ROOT/'self_filter_disabled.json')}):
            return LiveScan(values, -math.pi, 2*math.pi/len(values), .05, 12.,
                            pose or dict(zip(('x','y','a'), self.model.laser)))

    def test_all_recorded_post_hits_removed_without_altering_other_returns(self):
        scans = json.loads((ROOT/'fixtures/posts-raw-20261019.json').read_text())
        self.assertEqual(len(scans), 6)
        for scan in scans:
            values = [math.inf if v is None else v for v in scan['ranges']]
            result, indices, counts = self.model.filter(values, scan['angle_min'], scan['angle_increment'], scan['range_min'], scan['range_max'])
            self.assertTrue(all(v >= 8 for v in counts.values()), counts)
            self.assertLess(len(indices), len(values)*.05)
            for i, (old, new) in enumerate(zip(values, result)):
                if i in indices: self.assertTrue(math.isnan(new))
                else: self.assertEqual(old, new)

    def test_foreground_and_background_in_post_bearing_are_preserved(self):
        # Same angle as a post; neither a closer hand nor a far wall is a post.
        post = self.model.posts[0]; lx, ly, yaw = self.model.laser
        a = math.atan2(post.y-ly, post.x-lx)-yaw
        i = round(((a+math.pi)%(2*math.pi))/(2*math.pi/1080))%1080
        for distance in (.10, .18, .40, 2.):
            values = [math.inf]*1080; values[i] = distance
            result, indices, _ = self.model.filter(values, -math.pi, 2*math.pi/1080, .05, 12.)
            self.assertEqual(result[i], distance); self.assertNotIn(i, indices)

    def test_unmeasured_post_yaw_covers_physical_square_corners(self):
        for post in self.model.posts:
            self.assertTrue(post.orientation_unknown)
            for angle in (0., .2, math.pi/4, math.pi/2):
                c,s=math.cos(angle),math.sin(angle)
                for x in (-post.depth/2,post.depth/2):
                    for y in (-post.width/2,post.width/2):
                        self.assertTrue(post.contains(post.x+c*x-s*y,post.y+s*x+c*y,self.model.margin))
            radius=post.enclosing_radius(self.model.margin)
            self.assertFalse(post.contains(post.x+radius+.001,post.y,self.model.margin))
            self.assertIsNone(post.ray_entry((post.x+radius+.001,post.y),(0.,1.),self.model.margin))

    def test_unknown_yaw_exclusion_still_rejects_unsafe_profile(self):
        data=copy.deepcopy(DATA);data['posts'][1]['x']=.27
        with self.assertRaises(ValueError):SelfFilterModel(data)
        data=copy.deepcopy(DATA);data['posts'][0]['orientation_unknown']='yes'
        with self.assertRaises(ValueError):SelfFilterModel(data)

    def test_obstacle_next_to_post_still_blocks_motion(self):
        values = self.room_scan(); lx, ly, yaw = self.model.laser
        x, y = .20, .14
        a = math.atan2(y-ly, x-lx)-yaw; i = round(((a+math.pi)%(2*math.pi))/(2*math.pi/1080))%1080
        values[i] = math.hypot(x-lx,y-ly)
        filtered, _, _ = self.model.filter(values, -math.pi, 2*math.pi/1080, .05, 12.)
        live = self.live(filtered)
        self.assertFalse(motion_clear(live.points, .1, 0.)[0])

    def test_post_shadow_cannot_be_filled_from_adjacent_rays(self):
        filtered, _, _ = self.model.filter(self.room_scan(), -math.pi, 2*math.pi/1080, .05, 12.)
        post = self.model.posts[0]; lx, ly, _ = self.model.laser
        point = (lx+1.5*(post.x-lx), ly+1.5*(post.y-ly))
        self.assertTrue(self.live(filtered, enabled=False).observed(*point))
        self.assertFalse(self.live(filtered).observed(*point))

    def test_missing_shadow_requires_separate_known_free_map_evidence(self):
        filtered, _, _ = self.model.filter(self.room_scan(), -math.pi, 2*math.pi/1080, .05, 12.)
        live = self.live(filtered)
        self.assertTrue(live.healthy)
        self.assertTrue(motion_clear(live.points, .1, 0.)[0])
        self.assertFalse(live.direction_clear(.1, known_free=lambda x,y:False)[0])
        self.assertTrue(live.direction_clear(.1, known_free=lambda x,y:True)[0])

    def test_tiny_post_shadow_hole_is_accepted_only_with_independent_map_check(self):
        values = [6.]*1080; inc = 2*math.pi/1080
        lx, ly, yaw = self.model.laser
        x, y = .30, -.246                                  # corridor sample inside a front post's shadow
        i = round(((math.atan2(y-ly, x-lx)-yaw+math.pi) % (2*math.pi))/inc) % 1080
        for k in (i-1, i, i+1): values[k] = math.nan       # 3-ray dropout
        live = self.live(values)
        self.assertTrue(live.self_model.shadowed(x, y))
        self.assertFalse(live.observed(x, y, margin=0.))
        self.assertTrue(live.bounded_gap(x, y, min_boundary_range=.6))
        self.assertFalse(live.direction_clear(.1)[0])                            # no map evidence: still stops
        self.assertFalse(live.direction_clear(.1, post_gap_free=lambda: False)[0])
        self.assertTrue(live.direction_clear(.1, post_gap_free=lambda: True)[0])
        near = [6.]*1080                                   # a flank return nearer than the sample: still rejected
        for k in range(i-1, i+2): near[k] = math.nan
        near[i+2] = .3
        self.assertFalse(self.live(near).bounded_gap(x, y, min_boundary_range=.6))

    def test_finite_observation_past_post_edge_is_usable(self):
        live = self.live([6.]*1080)
        post = self.model.posts[0]; lx, ly, _ = self.model.laser
        self.assertTrue(live.observed(lx+1.5*(post.x-lx), ly+1.5*(post.y-ly)))

    def test_changed_sensor_mount_stops_instead_of_using_wrong_exclusions(self):
        live = self.live(self.room_scan(), pose={'x':.02, 'y':-.005, 'a':math.pi})
        self.assertFalse(live.healthy)
        self.assertFalse(live.allows(.1, 0.)[0])

    def test_exclusion_cannot_be_expanded_outside_the_robot(self):
        for field, value in (('tolerance_m', .03), ('laser_pose', [.5,0.,0.])):
            data=copy.deepcopy(DATA); data[field]=value
            with self.assertRaises(ValueError): SelfFilterModel(data)
        for field, value in (('x', 2.), ('width', .4), ('y', math.nan)):
            data=copy.deepcopy(DATA); data['posts'][0][field]=value
            with self.assertRaises(ValueError): SelfFilterModel(data)

    def test_explicit_missing_profile_does_not_silently_disable_filtering(self):
        missing = ROOT/'fixtures/no-such-profile.json'
        self.assertFalse(missing.exists())
        with patch.dict(os.environ, {'MIRS_SELF_FILTER_CONFIG':str(missing)}):
            with self.assertRaises(FileNotFoundError): active_model()

    def test_wider_mask_covers_observed_post_edge_returns(self):
        for x,y in ((.2230,.1420),(.2288,.1442),(.2303,.1510),(.2638,-.1587),
                    (.2696,-.1684),(.2715,-.1653),(.2776,-.1668),(.2757,-.1700)):
            self.assertTrue(any(p.contains(x,y,self.model.margin) for p in self.model.posts))

    def test_wider_mask_preserves_returns_outside_registered_footprint(self):
        for x,y in ((.281,.14),(.281,-.14),(.30,.14),(.20,.14),(.35,-.14)):
            self.assertFalse(any(p.contains(x,y,self.model.margin) for p in self.model.posts))
        data=copy.deepcopy(DATA);data['tolerance_m']=.016
        with self.assertRaises(ValueError):SelfFilterModel(data)

    def test_box_mask_is_explicit_and_cannot_bypass_footprint_validation(self):
        data=copy.deepcopy(DATA);data['posts'][0]['mask_shape']='sector'
        with self.assertRaises(ValueError):SelfFilterModel(data)
        data=copy.deepcopy(DATA);data['posts'][0]['x']=.26
        with self.assertRaises(ValueError):SelfFilterModel(data)
        data=copy.deepcopy(DATA)
        for post in data['posts']:post.pop('mask_shape')
        self.assertTrue(all(p.mask_shape=='circle' for p in SelfFilterModel(data).posts))


if __name__ == '__main__': unittest.main()
