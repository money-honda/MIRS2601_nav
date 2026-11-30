import math
import os
from pathlib import Path
import unittest
from unittest.mock import patch

from live_scan_safety import LiveScan
from self_filter_model import load_model


PROFILE=Path(__file__).with_name('self_filter_config.json')


class RegisteredPostGapTests(unittest.TestCase):
    def setUp(self):
        self.model=load_model(PROFILE)
        self.pose=dict(zip(('x','y','a'),self.model.laser))
        self.increment=2*math.pi/1080
        self.point=(.3,.1867)

    def make(self,values,reverse=False):
        amin=-math.pi;increment=self.increment
        if reverse:
            values=list(reversed(values));amin+=1079*increment;increment=-increment
        with patch.dict(os.environ,{'MIRS_SELF_FILTER_CONFIG':str(PROFILE)}):
            return LiveScan(values,amin,increment,.05,12.,self.pose)

    def scan(self):
        # Actual post returns occupy only part of the explicit 12 cm mask.
        # Reproduce a bounded 16 degree dropout; do not make the full (much
        # wider) geometrical mask into an assumed solid laser return.
        values=[6.]*1080
        lx,ly,yaw=self.model.laser
        for post in self.model.posts:
            centre=round((math.atan2(post.y-ly,post.x-lx)-yaw+math.pi)/self.increment)%1080
            for i in range(centre-23,centre+24):values[i%1080]=math.nan
        return values

    def interval(self,values):
        # The left post's missing interval, separated from the right one.
        indices=[i for i in range(540) if not math.isfinite(values[i])]
        return min(indices),max(indices)

    def test_wider_registered_post_uses_map_without_claiming_a_live_observation(self):
        values=self.scan();lo,hi=self.interval(values)
        self.assertGreater((hi-lo+2)*self.increment,math.radians(12))
        live=self.make(values)
        self.assertFalse(live.observed(*self.point,margin=0.))
        self.assertTrue(live.bounded_gap(*self.point))
        self.assertEqual(live.allows(.1,0.,known_free=lambda x,y:True),(True,'clear'))

    def test_missing_or_occupied_map_never_authorizes_the_post_shadow(self):
        live=self.make(self.scan())
        self.assertFalse(live.allows(.1,0.)[0])
        self.assertFalse(live.allows(.1,0.,known_free=lambda x,y:False)[0])

    def test_unrelated_missing_wedge_stays_blocked_even_with_a_free_map(self):
        values=[6.]*1080
        for i in list(range(26))+list(range(1080-26,1080)):values[i]=math.nan
        live=self.make(values)
        self.assertFalse(live.bounded_gap(.4,0.))
        self.assertFalse(live.allows(.1,0.,known_free=lambda x,y:True)[0])

    def test_missing_wedge_must_match_one_post_not_merely_be_under_20_degrees(self):
        values=[6.]*1080
        for i in range(120,171):values[i]=math.nan
        angle=math.radians(44);lx,ly,_=self.model.laser
        point=(lx+.5*math.cos(angle),ly+.5*math.sin(angle))
        self.assertTrue(self.model.shadowed(*point))
        self.assertFalse(self.make(values).bounded_gap(*point))

    def test_near_boundary_return_does_not_support_a_wide_post_gap(self):
        values=self.scan();lo,hi=self.interval(values);values[lo-1]=.2
        live=self.make(values)
        self.assertFalse(live.bounded_gap(*self.point))
        self.assertFalse(live.allows(.1,0.,known_free=lambda x,y:True)[0])

    def test_a_large_or_one_sided_missing_interval_stays_blocked(self):
        values=self.scan();lo,hi=self.interval(values)
        for i in range(lo-20,hi+21):values[i%1080]=math.nan
        self.assertFalse(self.make(values).bounded_gap(*self.point))

    def test_a_real_obstacle_is_still_checked_independently(self):
        values=self.scan();values[0]=.35-self.pose['x']
        live=self.make(values)
        self.assertFalse(live.allows(.1,0.,known_free=lambda x,y:True)[0])

    def test_reversed_scan_order_preserves_post_gap_validation(self):
        live=self.make(self.scan(),reverse=True)
        self.assertTrue(live.bounded_gap(*self.point))
        self.assertTrue(live.allows(.1,0.,known_free=lambda x,y:True)[0])

    def test_ordinary_small_gap_keeps_the_existing_rule(self):
        values=[6.]*1080
        for i in list(range(10))+list(range(1070,1080)):values[i]=math.nan
        self.assertTrue(self.make(values).bounded_gap(.4,0.))


if __name__=='__main__':unittest.main()
