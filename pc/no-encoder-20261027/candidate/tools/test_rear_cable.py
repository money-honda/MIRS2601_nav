"""The requested rear rectangle never removes foreground, background or sides."""
import copy
import json
import math
import os
from pathlib import Path
import unittest
from unittest.mock import patch

from front_obstacle_logic import scan_healthy
from live_scan_safety import LiveScan
from robot_geometry import motion_clear
from self_filter_model import SelfFilterModel

HERE=Path(__file__).resolve().parent
PROFILE=HERE/'self_filter_config.json'
DATA=json.loads(PROFILE.read_text(encoding='utf-8'))


class RearCableTests(unittest.TestCase):
    def setUp(self):
        self.model=SelfFilterModel(DATA)
        self.pose=dict(zip(('x','y','a'),self.model.laser))
        self.environment=patch.dict(os.environ,{'MIRS_SELF_FILTER_CONFIG':str(PROFILE)})
        self.environment.start()
        self.addCleanup(self.environment.stop)
        self.inc=math.pi/360

    def live(self,values):return LiveScan(values,-math.pi,self.inc,.05,12.,self.pose)

    def filtered(self,values):return self.model.filter(values,-math.pi,self.inc,.05,12.)

    def test_box_is_exactly_rear20_to45_cm_full50_cm_width(self):
        zone=self.model.rear_cable_zone
        lx,ly,_=self.model.laser
        for x in (-.45,-.3,-.2):
            for y in (-.25,0.,.25):self.assertTrue(zone.contains(lx+x,ly+y))
        for x,y in ((-.451,0.),(-.199,0.),(-.3,-.251),(-.3,.251),(.3,0.)):
            self.assertFalse(zone.contains(lx+x,ly+y))
        self.assertAlmostEqual(zone.x_max-zone.x_min,.25)
        self.assertAlmostEqual(zone.y_max-zone.y_min,.5)
        self.assertEqual(len(self.model.posts),4)

    def test_only_measurements_within_box_are_removed_on_same_rear_bearing(self):
        for distance in (.19,.20,.30,.40,.44,.45,.46,.49,2.):
            with self.subTest(distance=distance):
                values=[6.]*720;values[360]=distance
                filtered,indices,counts=self.filtered(values)
                removed=.2<=distance<=.45
                self.assertEqual(360 in indices,removed)
                self.assertEqual(counts['rear_cable_zone'],int(removed))
                if removed:self.assertTrue(math.isnan(filtered[360]))
                else:self.assertEqual(filtered[360],distance)
                if distance in (.19,.46,.49):
                    self.assertFalse(motion_clear(self.live(filtered).points,.1,0.)[0])

    def test_nan_inf_and_points_outside_rectangle_are_unchanged(self):
        values=[6.]*720;values[360]=math.nan;values[361]=math.inf
        values[0]=.30;values[180]=.45;values[540]=.45
        filtered,indices,_=self.filtered(values)
        self.assertNotIn(360,indices);self.assertNotIn(361,indices)
        self.assertTrue(math.isnan(filtered[360]));self.assertTrue(math.isinf(filtered[361]))
        for i in (0,180,540):self.assertEqual(filtered[i],values[i])

    def test_absent_cable_echo_remains_unknown_even_at_near_boundary(self):
        values=[6.]*720;values[360]=.30
        filtered,_,_=self.filtered(values)
        live=self.live(filtered)
        lx,ly,_=self.model.laser
        self.assertFalse(self.model.shadowed(lx-.19,ly))
        self.assertTrue(self.model.shadowed(lx-.20,ly))
        self.assertTrue(self.model.shadowed(lx-.45,ly))
        self.assertFalse(live.observed(lx-.20,ly,margin=0.))
        self.assertFalse(live.observed(lx-.45,ly))

    def test_real_farther_return_on_same_bearing_is_preserved_and_usable(self):
        values=[6.]*720
        filtered,_,_=self.filtered(values)
        lx,ly,_=self.model.laser
        self.assertTrue(self.live(filtered).observed(lx-.45,ly))

    def test_thin_cable_does_not_block_forward_or_rotation_in_clear_room(self):
        values=[6.]*720
        values[358:363]=[.31]*5
        filtered,_,counts=self.filtered(values)
        self.assertEqual(counts['rear_cable_zone'],5)
        live=self.live(filtered)
        self.assertTrue(live.healthy)
        self.assertTrue(live.allows(.1,0.,known_free=lambda x,y:True)[0])
        self.assertTrue(live.allows(0.,.2,known_free=lambda x,y:True)[0])

    def test_dense_blind_rear_area_is_still_unhealthy(self):
        values=[6.]*720
        zone=self.model.rear_cable_zone
        lx,ly,yaw=self.model.laser
        for i in range(720):
            a=yaw-math.pi+i*self.inc
            direction=(math.cos(a),math.sin(a))
            entry=zone.ray_entry((lx,ly),direction)
            if entry is not None:
                d=entry+.001
                if zone.contains(lx+d*direction[0],ly+d*direction[1]):values[i]=d
        filtered,_,counts=self.filtered(values)
        self.assertGreater(counts['rear_cable_zone']*self.inc,math.pi/4)
        self.assertFalse(self.live(filtered).healthy)
        self.assertFalse(self.live(filtered).allows(.1,0.)[0])

    def test_profile_rejects_expansion_and_requires_reverse_disabled(self):
        for name,value in (('rear_start_m',.199),('rear_end_m',.451),('half_width_m',.251),
                           ('rear_start_m',math.nan),('half_width_m',0.),('enabled','yes')):
            with self.subTest(name=name,value=value):
                data=copy.deepcopy(DATA);data['rear_cable_exclusion'][name]=value
                with self.assertRaises(ValueError):SelfFilterModel(data)
        with patch('navigation_policy.REVERSE_ENABLED',True):
            with self.assertRaises(ValueError):SelfFilterModel(DATA)
        with patch('navigation_policy.REVERSE_ENABLED',True):
            data=copy.deepcopy(DATA);data['rear_cable_exclusion']['enabled']=False
            self.assertIsNone(SelfFilterModel(data).rear_cable_zone)


if __name__=='__main__':unittest.main()
