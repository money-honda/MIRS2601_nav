import math,unittest
import numpy as np
from robot_geometry import GEOMETRY,RobotGeometry,motion_clear
from front_obstacle_logic import front_clear,scan_healthy,StopGate
from live_scan_safety import LiveScan
from pin_nav_core import Grid,avoidance_path,follow
from test_pin_nav_core import info


class PolicyTests(unittest.TestCase):
    def scan(self,values=None,a=0):
        return LiveScan(values if values is not None else [4.]*720,-math.pi,math.pi/360,.05,20,{'x':0,'y':0,'a':a})

    def test_central_distance_thresholds(self):
        self.assertTrue(motion_clear([(.51,0)],.1,0)[0])
        self.assertFalse(motion_clear([(.50,0)],.1,0)[0])
        self.assertTrue(motion_clear([(0,.31)],.1,0)[0])
        self.assertFalse(motion_clear([(0,.30)],.1,0)[0])
        self.assertTrue(motion_clear([(-.51,0)],-.01,0)[0])
        self.assertFalse(motion_clear([(-.50,0)],-.1,0)[0])

    def test_turn_away_does_not_ignore_square_corners(self):
        self.assertTrue(motion_clear([(.45,0)],0,.2)[0])
        self.assertFalse(motion_clear([(.35,0)],0,.2)[0])
        self.assertGreater(GEOMETRY.turn_radius,.35)
        self.assertAlmostEqual(RobotGeometry(shape='cylinder').turn_radius,.30)

    def test_all_quadrants_required(self):
        self.assertTrue(self.scan().healthy)
        self.assertTrue(self.scan(a=math.pi).healthy)
        for bad in (float('nan'),float('inf'),0.):
            self.assertFalse(self.scan([bad]*720).allows(.1,0)[0])
        values=[4.]*720;values[:180]=[float('nan')]*180
        self.assertFalse(self.scan(values).healthy)

    def test_missing_beam_not_interpreted_as_unknown_free(self):
        scan=self.scan();self.assertTrue(scan.allows(.1,0)[0]);self.assertTrue(scan.allows(0,.25)[0])
        values=[4.]*720;values[360]=float('nan')
        # One absent ray can be supported by valid neighboring measurements.
        scan=self.scan(values);self.assertTrue(scan.healthy);self.assertTrue(scan.observed(.6,0))
        values=[4.]*720
        for i in range(320,401):values[i]=float('nan')
        scan=self.scan(values);self.assertTrue(scan.healthy);self.assertFalse(scan.allows(.1,0)[0])

    def test_rear_facing_laser_and_offset(self):
        scan=self.scan(a=math.pi);self.assertTrue(scan.observed(.5,0))
        values=[4.]*720;values[0]=.45
        scan=self.scan(values,a=math.pi)
        self.assertFalse(scan.allows(.1,0)[0]);self.assertTrue(scan.allows(0,.25)[0])

    def test_detour_around_front_return(self):
        p={'x':2.,'y':3.,'a':0.};hit=(2.48,3.)
        grid=Grid(info(200,200,.05),np.zeros(40000),obstacles=[hit])
        path=avoidance_path(p,(4.,3.),grid,[(.48,0)])
        v,w,_,_=follow(p,path,1,grid)
        self.assertEqual(v,0);self.assertGreater(abs(w),.05)
        self.assertTrue(all(grid.segment(a,b) for a,b in zip(path,path[1:])))
        self.assertTrue(motion_clear([(.48,0)],v,w)[0])

    def test_no_detour_through_surrounding_wall(self):
        grid=Grid(info(),np.zeros(10000))
        with self.assertRaises(ValueError):avoidance_path({'x':2.,'y':3.,'a':0.},(4.,3.),grid,[(.32,0)])

    def test_fault_latch_still_requires_reset(self):
        gate=StopGate();self.assertFalse(gate.decide(True,False,True,True,True)[0]);self.assertTrue(gate.latched)
        self.assertFalse(gate.decide(True,True,True,True,True)[0])


if __name__=='__main__':unittest.main()
