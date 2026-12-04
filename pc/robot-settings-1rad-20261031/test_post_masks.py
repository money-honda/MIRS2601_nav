"""Boundary, obstacle-retention and source/filtered-scan regression checks."""
import copy
import json
import math
import os
from pathlib import Path
import sys
import unittest

HERE=Path(__file__).resolve().parent
TOOLS=HERE/'candidate/tools'
sys.path.insert(0,str(TOOLS))
os.environ['MIRS_SELF_FILTER_CONFIG']=str(TOOLS/'self_filter_config.json')
from self_filter_model import SelfFilterModel
from live_scan_safety import LiveScan
from robot_geometry import GEOMETRY,motion_clear

DATA=json.loads((TOOLS/'self_filter_config.json').read_text(encoding='utf-8'))


class PostMaskTests(unittest.TestCase):
    def setUp(self):
        self.model=SelfFilterModel(DATA)
        self.pose=dict(zip(('x','y','a'),self.model.laser))

    def scan_at(self,x,y,model=None):
        model=model or self.model
        lx,ly,yaw=model.laser
        raw=[3.]*720
        # Place the selected measurement exactly on beam 360.
        inc=2*math.pi/len(raw)
        amin=math.atan2(y-ly,x-lx)-yaw-360*inc
        raw[360]=math.hypot(x-lx,y-ly)
        filtered,indices,counts=model.filter(raw,amin,inc,.05,12.)
        return raw,filtered,indices,counts,amin,inc

    def test_all_four_centres_and_physical_sizes_unchanged(self):
        lx,ly,_=self.model.laser
        self.assertEqual({(round(p.x-lx,5),round(p.y-ly,5)) for p in self.model.posts},
                         {(.25,.25),(.25,-.25),(-.25,.25),(-.25,-.25)})
        for post in self.model.posts:
            self.assertEqual((post.width,post.depth),(.02,.02))
            self.assertEqual(post.exclusion_radius(self.model.margin),.04)
        self.assertEqual(self.model.margin,.015)
        self.assertEqual(GEOMETRY.other_limit,.5)

    def test_inside_boundary_outside_in_many_directions(self):
        # Disable the independent cable zone to test each post's exact circle.
        data=copy.deepcopy(DATA);data.pop('rear_cable_exclusion')
        model=SelfFilterModel(data)
        for post in model.posts:
            for a in (math.tau*i/32 for i in range(32)):
                for radius,removed in ((.0295,True),(.039999,True),(.04,True),(.040001,False),(.045,False)):
                    with self.subTest(post=post.name,angle=a,radius=radius):
                        x,y=post.x+radius*math.cos(a),post.y+radius*math.sin(a)
                        raw,filtered,indices,counts,_,_=self.scan_at(x,y,model)
                        self.assertEqual(math.isnan(filtered[360]),removed)
                        self.assertEqual(360 in indices,removed)
                        self.assertEqual(counts[post.name],int(removed))
                        if not removed:self.assertEqual(raw[360],filtered[360])

    def test_circle_does_not_remove_corners_of_eight_cm_square(self):
        post=self.model.posts[0]
        raw,filtered,indices,_,_,_=self.scan_at(post.x+.039,post.y+.039)
        self.assertEqual(raw,filtered)
        self.assertEqual(indices,[])

    def test_post_bearing_foreground_and_background_still_retained(self):
        data=copy.deepcopy(DATA);data.pop('rear_cable_exclusion')
        model=SelfFilterModel(data)
        lx,ly,_=model.laser
        for post in model.posts:
            a=math.atan2(post.y-ly,post.x-lx)
            for distance in (.20,.30,.40,.49,.50,.51,2.):
                raw,filtered,indices,_,_,_=self.scan_at(lx+distance*math.cos(a),ly+distance*math.sin(a),model)
                self.assertEqual(raw,filtered)
                self.assertEqual(indices,[])

    def test_new_masked_return_verified_from_raw_but_not_free_space(self):
        post=self.model.posts[0]
        lx,ly,_=self.model.laser
        direction=math.atan2(post.y-ly,post.x-lx)
        x,y=post.x+.035*math.cos(direction),post.y+.035*math.sin(direction)
        raw,filtered,_,_,amin,inc=self.scan_at(x,y)
        live=LiveScan(filtered,amin,inc,.05,12.,self.pose,source_ranges=raw)
        self.assertTrue(live.healthy)
        self.assertEqual(live.masked_return_count,1)
        self.assertTrue(self.model.shadowed(x,y))
        self.assertFalse(live.observed(x,y))
        for value in (math.inf,.01,4.):
            changed=list(filtered);changed[360]=value
            with self.assertRaises(ValueError):LiveScan(changed,amin,inc,.05,12.,self.pose,source_ranges=raw)

    def test_obstacles_outside_masks_and_sensor_faults_still_stop(self):
        for x,y in ((.405,-.005),(.005,.395),(.005,-.405)):
            raw,filtered,_,_,amin,inc=self.scan_at(x,y)
            self.assertEqual(raw,filtered)
            live=LiveScan(filtered,amin,inc,.05,12.,self.pose,source_ranges=raw)
            self.assertFalse(motion_clear(live.points,.1,0.)[0])
        for raw in ([math.nan]*720,[math.inf]*720,[0.]*720):
            filtered,_,_=self.model.filter(raw,-math.pi,math.tau/720,.05,12.)
            live=LiveScan(filtered,-math.pi,math.tau/720,.05,12.,self.pose,source_ranges=raw)
            self.assertFalse(live.healthy)

    def test_rear_cable_rectangle_unchanged(self):
        lx,ly,_=self.model.laser
        zone=self.model.rear_cable_zone
        self.assertAlmostEqual(zone.x_min,lx-.45)
        self.assertAlmostEqual(zone.x_max,lx-.20)
        self.assertAlmostEqual(zone.y_min,ly-.25)
        self.assertAlmostEqual(zone.y_max,ly+.25)
        for distance,removed in ((.1999,False),(.20,True),(.45,True),(.4501,False)):
            raw,filtered,_,_,_,_=self.scan_at(lx-distance,ly)
            self.assertEqual(math.isnan(filtered[360]),removed)

    def test_legacy_profile_still_loads_with_old_radius(self):
        data=copy.deepcopy(DATA)
        for post in data['posts']:post.pop('mask_radius_m')
        model=SelfFilterModel(data)
        for post in model.posts:self.assertAlmostEqual(post.exclusion_radius(model.margin),math.sqrt(2)*.01+.015)

    def test_invalid_or_broader_circles_rejected(self):
        for radius in (.040001,.05,.01,0.,-1.,math.inf,math.nan,True,'0.04'):
            data=copy.deepcopy(DATA);data['posts'][0]['mask_radius_m']=radius
            with self.subTest(radius=radius),self.assertRaises(ValueError):SelfFilterModel(data)
        for fields in ({'mask_shape':'box'},{'orientation_unknown':False},{'mask_size_m':.08},{'x':.28,'y':.28}):
            data=copy.deepcopy(DATA);data['posts'][0].update(fields)
            with self.subTest(fields=fields),self.assertRaises(ValueError):SelfFilterModel(data)


if __name__=='__main__':unittest.main(verbosity=2)
