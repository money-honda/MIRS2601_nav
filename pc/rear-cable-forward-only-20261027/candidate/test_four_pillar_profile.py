"""Physical corner returns, circular safety and unchanged missing-data policy."""
import copy
from dataclasses import replace
import json
import math
import os
from pathlib import Path
import unittest
from unittest.mock import patch

from robot_geometry import GEOMETRY, motion_clear
from self_filter_model import SelfFilterModel, active_model
from live_scan_safety import LiveScan
from front_obstacle_logic import scan_healthy

ROOT=Path(__file__).resolve().parent
PROFILE=ROOT/'pillars_only_test_profile.json'
DATA=json.loads(PROFILE.read_text(encoding='utf-8'))


class FourPillarProfileTests(unittest.TestCase):
    def setUp(self):
        active_model.cache_clear() if hasattr(active_model,'cache_clear') else None
        self.model=SelfFilterModel(DATA)
        self.n=1440
        self.inc=2*math.pi/self.n
        self.pose=dict(zip(('x','y','a'),self.model.laser))
        self.environment=patch.dict(os.environ,{'MIRS_SELF_FILTER_CONFIG':str(PROFILE)})
        self.environment.start()
        self.addCleanup(self.environment.stop)

    def raw_room(self):
        values=[]
        lx,ly,yaw=self.model.laser
        for i in range(self.n):
            angle=yaw-math.pi+i*self.inc
            direction=(math.cos(angle),math.sin(angle))
            hits=[replace(p,orientation_unknown=False).ray_entry((lx,ly),direction,0.) for p in self.model.posts]
            values.append(min((d for d in hits if d is not None),default=6.))
        return values

    def filtered(self,raw):
        return self.model.filter(raw,-math.pi,self.inc,.05,12.)

    def live(self,values):
        return LiveScan(values,-math.pi,self.inc,.05,12.,self.pose)

    def test_four_twenty_mm_corner_posts_relative_to_lidar(self):
        lx,ly,_=self.model.laser
        self.assertEqual(len(self.model.posts),4)
        self.assertEqual({(round(p.x-lx,4),round(p.y-ly,4)) for p in self.model.posts},
                         {(.25,.25),(.25,-.25),(-.25,.25),(-.25,-.25)})
        for p in self.model.posts:
            self.assertEqual((p.width,p.depth),(.02,.02))
            self.assertIsNone(p.mask_size_m)
            self.assertLess(p.enclosing_radius(self.model.margin),.03)

    def test_four_physical_posts_removed_all_other_measurements_identical(self):
        raw=self.raw_room()
        filtered,indices,counts=self.filtered(raw)
        self.assertTrue(all(n>0 for n in counts.values()),counts)
        self.assertLess(len(indices),self.n*.10)
        self.assertTrue(scan_healthy(filtered,-math.pi,self.inc,.05,12.,self.pose))
        for i,(old,new) in enumerate(zip(raw,filtered)):
            if i in indices:self.assertTrue(math.isnan(new))
            else:self.assertEqual(old,new)
        self.assertTrue(motion_clear(self.live(filtered).points,.1,0.)[0])

    def test_closer_and_farther_points_on_every_post_bearing_preserved(self):
        for post in self.model.posts:
            angle=math.atan2(post.y-self.pose['y'],post.x-self.pose['x'])
            i=round(((angle-self.pose['a']+math.pi)%(2*math.pi))/self.inc)%self.n
            for distance in (.20,.30,.40,.499,.50,.501,2.):
                with self.subTest(post=post.name,distance=distance):
                    raw=[6.]*self.n;raw[i]=distance
                    filtered,indices,_=self.filtered(raw)
                    self.assertEqual(filtered[i],distance)
                    self.assertNotIn(i,indices)
                    if distance<=.50:
                        self.assertFalse(motion_clear(self.live(filtered).points,.1,0.)[0])

    def test_missing_post_shadow_remains_unobserved(self):
        filtered,_,_=self.filtered(self.raw_room())
        live=self.live(filtered)
        for post in self.model.posts:
            lx,ly,_=self.model.laser
            point=(lx+1.5*(post.x-lx),ly+1.5*(post.y-ly))
            self.assertTrue(self.model.shadowed(*point))
            self.assertFalse(live.observed(*point))

    def test_sensor_loss_and_large_blind_wedge_still_stop(self):
        for values in ([math.nan]*self.n,[math.inf]*self.n,[0.]*self.n):
            self.assertFalse(self.live(values).allows(.1,0.)[0])
        values=[6.]*self.n
        values[:self.n//8+1]=[math.nan]*(self.n//8+1)
        self.assertFalse(self.live(values).healthy)

    def test_changed_laser_pose_still_rejected(self):
        wrong=dict(self.pose,x=self.pose['x']+.01)
        self.assertFalse(LiveScan([6.]*self.n,-math.pi,self.inc,.05,12.,wrong).healthy)

    def test_direction_samples_stay_inside_half_metre_circle(self):
        for direction in (-.1,.1):
            live=self.live([6.]*self.n)
            observed=[]
            def record(x,y,margin=0.):
                observed.append((x,y))
                return True
            live.observed=record
            self.assertTrue(live.direction_clear(direction)[0])
            self.assertEqual(len(observed),21)
            self.assertTrue(all(math.hypot(x-self.pose['x'],y-self.pose['y'])<=.500000001 for x,y in observed))
            self.assertTrue(all((x-self.pose['x'])*direction>0 for x,y in observed))

    def test_full_live_check_allows_open_room_with_separate_known_free_map(self):
        filtered,_,_=self.filtered(self.raw_room())
        live=self.live(filtered)
        for linear,angular in ((.1,0.),(-.1,0.),(0.,.2),(.1,.1)):
            with self.subTest(linear=linear,angular=angular):
                self.assertTrue(live.allows(linear,angular,known_free=lambda x,y:True)[0])

    def test_new_geometry_covers_disk_and_stays_half_metre_policy(self):
        self.assertEqual(GEOMETRY.shape,'cylinder')
        self.assertEqual(GEOMETRY.cylinder_radius,.375)
        self.assertEqual((GEOMETRY.front_limit,GEOMETRY.rear_limit,GEOMETRY.other_limit),(.5,.5,.5))
        self.assertEqual(GEOMETRY.turn_radius,.5)
        self.assertTrue(GEOMETRY.inside_body(0.,.3749))
        self.assertFalse(GEOMETRY.inside_body(0.,.3751))


if __name__=='__main__':unittest.main()
