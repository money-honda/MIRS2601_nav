"""Cruise and two-metre avoidance regressions, no ROS or physical I/O."""
import math,unittest
import numpy as np
from live_scan_safety import LiveScan
from navigation_policy import (MAX_LINEAR_SPEED,CAUTIOUS_SPEED,cruise_clear,
                               route_obstacle,speed_limit,ramp_speed,guarded_linear)
from pin_nav_core import Grid,follow
from test_pin_nav_core import info


def scan(ranges=None):
    return LiveScan([4.]*720 if ranges is None else ranges,-math.pi,math.pi/360,
                    .05,20,{'x':0.,'y':0.,'a':0.})


class CruiseTests(unittest.TestCase):
    def test_open_map_uses_exact_direct_line(self):
        for unknown in (False,True):
            grid=Grid(info(),np.full(10000,-1 if unknown else 0))
            self.assertEqual(grid.plan((1.,2.),(4.1,4.3)),[[1.,2.],[4.1,4.3]])

    def test_two_metre_route_corridor(self):
        self.assertTrue(route_obstacle([(2.,0)]))
        self.assertFalse(route_obstacle([(2.01,0)]))
        self.assertFalse(route_obstacle([(1.,.8),(-1.,0)]))
        self.assertFalse(route_obstacle([(1.5,0)],distance=1.))
        self.assertTrue(route_obstacle([(0.,1.8)],heading=math.pi/2))

    def test_extra_speed_requires_clear_scan_all_around(self):
        self.assertTrue(cruise_clear(scan()))
        for index,distance in ((360,1.8),(180,.60),(0,.60)):
            values=[4.]*720;values[index]=distance
            self.assertFalse(cruise_clear(scan(values)))
            self.assertLessEqual(guarded_linear(.4,0,scan(values)),CAUTIOUS_SPEED)
        values=[4.]*720;values[342:379]=[float('nan')]*37
        self.assertTrue(scan(values).healthy)
        self.assertFalse(cruise_clear(scan(values)))
        self.assertFalse(cruise_clear(scan([float('inf')]*720)))

    def test_speed_cap_corners_arrival_and_acceleration(self):
        live=scan()
        self.assertEqual(speed_limit(live,0.,0.,3.,3.),.3)
        self.assertEqual(guarded_linear(1.,0.,live),.3)
        self.assertLessEqual(abs(guarded_linear(-1.,0.,live)),.15)
        for heading,angular,waypoint,goal in ((.1,0.,3.,3.),(0.,.1,3.,3.),(0.,0.,.5,3.),(0.,0.,3.,.5)):
            self.assertEqual(speed_limit(live,heading,angular,waypoint,goal),CAUTIOUS_SPEED)
        speed=0.
        for _ in range(40):
            new=ramp_speed(.3,speed,.1)
            self.assertLessEqual(new-speed,.010000001);speed=new
        self.assertEqual(speed,MAX_LINEAR_SPEED)
        self.assertEqual(ramp_speed(0.,speed,.1),0.)
        self.assertEqual(ramp_speed(.08,speed,.1),.08)
        self.assertLessEqual(ramp_speed(.2,0.,10.),.015000001)

    def test_straight_heading_and_corner_braking(self):
        grid=Grid(info(),np.zeros(10000))
        v,w,_,_=follow({'x':1.,'y':2.,'a':0.},[[1.,2.],[4.,2.]],1,grid,.2)
        self.assertEqual((v,w),(.2,0.))
        v,_,index,_=follow({'x':1.,'y':2.,'a':0.},[[1.,2.],[1.3,2.],[1.3,4.]],1,grid,.2)
        self.assertEqual(index,1);self.assertLess(v,.11)


if __name__=='__main__':unittest.main()
