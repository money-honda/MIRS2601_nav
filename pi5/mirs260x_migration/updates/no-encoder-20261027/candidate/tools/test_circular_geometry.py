"""Boundary and compatibility checks for the completed physical robot."""
from dataclasses import replace
import math
import struct
import unittest

from front_obstacle_logic import front_clear,scan_healthy
from robot_geometry import GEOMETRY,RobotGeometry,motion_clear


class CircularGeometryTests(unittest.TestCase):
    def setUp(self):
        self.pose={'x':GEOMETRY.radial_reference_x,'y':GEOMETRY.radial_reference_y,'a':math.pi}

    def point(self,distance,angle,geometry=GEOMETRY):
        return (geometry.radial_reference_x+distance*math.cos(angle),
                geometry.radial_reference_y+distance*math.sin(angle))

    def scan(self,distance,index,pose=None,geometry=GEOMETRY):
        values=[6.]*720;values[index]=distance
        return front_clear(values,-math.pi,math.pi/360,.05,12.,pose or self.pose,geometry)

    def test_stop_boundary_every_degree_all_motion_directions(self):
        motions=((0.,0.),(.1,0.),(-.1,0.),(0.,.3),(0.,-.3),(.1,.3),(-.1,-.3))
        for degrees in range(360):
            for distance in (.4999,.5,.5001):
                for linear,angular in motions:
                    with self.subTest(degrees=degrees,distance=distance,motion=(linear,angular)):
                        self.assertEqual(motion_clear([self.point(distance,math.radians(degrees))],linear,angular)[0],distance>.5)

    def test_just_outside_stop_radius_is_clear_at_rest_and_during_spin(self):
        for degrees in range(360):
            for angular in (0.,-.3,.3):
                with self.subTest(degrees=degrees,angular=angular):
                    self.assertEqual(motion_clear([self.point(.5001,math.radians(degrees))],0.,angular),(True,'clear'))

    def test_front_clear_checks_all_angles_including_side_and_rear(self):
        for index in range(720):
            for distance in (.4999,.5,.5001):
                with self.subTest(index=index,distance=distance):
                    allowed,reason,nearest_x=self.scan(distance,index)
                    self.assertEqual(allowed,distance>.5)
                    if distance<=.5:
                        self.assertEqual(reason,'front_obstacle')
                        expected=self.pose['x']+distance*math.cos(self.pose['a']-math.pi+index*math.pi/360)
                        self.assertAlmostEqual(nearest_x,expected)
                    else:self.assertIsNone(nearest_x)

    def test_radial_origin_is_lidar_not_base_link(self):
        geometry=replace(GEOMETRY,radial_reference_x=.08,radial_reference_y=-.04)
        pose={'x':.08,'y':-.04,'a':.7}
        for degrees in range(360):
            point=self.point(.5,math.radians(degrees),geometry)
            self.assertFalse(motion_clear([point],0.,0.,geometry)[0])
        self.assertTrue(motion_clear([(.08,.4601)],0.,0.,geometry)[0])
        self.assertFalse(self.scan(.5,360,pose,geometry)[0])
        self.assertTrue(self.scan(.5001,360,pose,geometry)[0])

    def test_completed_disc_covers_frame_and_all_pillar_corners(self):
        self.assertEqual((GEOMETRY.shape,GEOMETRY.width,GEOMETRY.length,GEOMETRY.cylinder_radius),('cylinder',.75,.75,.375))
        for degrees in range(360):
            angle=math.radians(degrees)
            self.assertTrue(GEOMETRY.inside_body(.3749*math.cos(angle),.3749*math.sin(angle)))
            self.assertFalse(GEOMETRY.inside_body(.3751*math.cos(angle),.3751*math.sin(angle)))
        for x in (-.26,-.24,.24,.26):
            for y in (-.26,-.24,.24,.26):self.assertTrue(GEOMETRY.inside_body(x,y))
        self.assertAlmostEqual(GEOMETRY.turn_radius,.5)

    def test_future_body_still_stops_outside_radial_threshold(self):
        self.assertGreater(GEOMETRY.radial_distance(.55,0.),.5)
        self.assertEqual(motion_clear([(.55,0.)],.3,0.),(False,'swept_obstacle'))
        self.assertEqual(motion_clear([(.55,0.)],0.,0.),(True,'clear'))
        self.assertEqual(motion_clear([(-.55,0.)],-.3,0.),(False,'swept_obstacle'))

    def test_explicit_square_preserves_legacy_directional_policy(self):
        square=RobotGeometry(shape='square',width=.5,length=.5,cylinder_radius=.25,
                             front_limit=.5,rear_limit=.5,other_limit=.3,margin=.03)
        self.assertEqual(motion_clear([(.49,0.)],.1,0.,square),(False,'front_obstacle'))
        self.assertEqual(motion_clear([(-.49,0.)],-.1,0.,square),(False,'rear_obstacle'))
        self.assertEqual(motion_clear([(0.,.35)],0.,.3,square),(False,'rotation_obstacle'))
        self.assertEqual(motion_clear([(0.,.49)],.1,0.,square),(True,'clear'))
        self.assertEqual(motion_clear([(.49,0.)],0.,0.,square),(True,'clear'))
        pose={'x':0.,'y':0.,'a':0.}
        values=[6.]*720;values[0]=.49
        self.assertEqual(front_clear(values,-math.pi,math.pi/360,.05,12.,pose,square),(True,'clear',None))
        values[360]=.49
        self.assertEqual(front_clear(values,-math.pi,math.pi/360,.05,12.,pose,square),(False,'front_obstacle',.49))

    def test_missing_or_invalid_scan_cannot_clear_cylinder(self):
        cases=[[],[math.nan]*720,[math.inf]*720,[0.]*720,[13.]*720]
        for values in cases:
            with self.subTest(values=values[:2]):
                self.assertEqual(front_clear(values,-math.pi,math.pi/360,.05,12.,self.pose),(False,'insufficient_scan',None))
        values=[6.]*720
        # A 45-degree blind wedge straddling quadrants must still fail.
        for index in range(45,136):values[index]=math.nan
        self.assertFalse(scan_healthy(values,-math.pi,math.pi/360,.05,12.,self.pose))
        self.assertFalse(front_clear(values,-math.pi,math.pi/360,.05,12.,self.pose)[0])
        for amin,increment,minimum,maximum in ((math.nan,.01,.05,12.),(-math.pi,0.,.05,12.),
                                                (-math.pi,math.inf,.05,12.),(-math.pi,.01,12.,.05),
                                                (-math.pi,.01,0.,12.),(-math.pi,.01,.05,math.inf)):
            self.assertFalse(front_clear([6.]*720,amin,increment,minimum,maximum,self.pose)[0])

    def test_small_post_sized_missing_intervals_keep_health_check(self):
        values=[6.]*720
        for centre in (90,270,450,630):
            for index in range(centre-9,centre+10):values[index]=math.nan
        self.assertTrue(scan_healthy(values,-math.pi,math.pi/360,.05,12.,self.pose))

    def test_partial_scan_cannot_claim_all_direction_clearance(self):
        # A 270-degree scan can populate all four quadrants while leaving a
        # completely unobserved rear/side wedge. It is not a complete scan.
        for count in (360,540,700):
            values=[6.]*count
            self.assertFalse(scan_healthy(values,-math.pi,math.pi/360,.05,12.,self.pose))
            self.assertEqual(front_clear(values,-math.pi,math.pi/360,.05,12.,self.pose),(False,'insufficient_scan',None))
        # Either sign and common endpoint-inclusive conventions remain valid.
        for count,increment in ((720,math.pi/360),(721,math.pi/360),(720,-math.pi/360)):
            self.assertTrue(scan_healthy([6.]*count,-math.pi,increment,.05,12.,self.pose))

    def test_ros_float32_scan_metadata_preserves_health_and_stop_boundary(self):
        f32=lambda value:struct.unpack('f',struct.pack('f',value))[0]
        for index in range(0,720,90):
            for distance in (.499,.5,.501):
                values=[f32(6.)]*720;values[index]=f32(distance)
                args=(values,f32(-math.pi),f32(math.pi/360),f32(.05),f32(12.),self.pose)
                self.assertTrue(scan_healthy(*args))
                self.assertEqual(front_clear(*args)[0],distance>.5)


if __name__=='__main__':unittest.main()
