"""Short reversing and observed 50 cm travel clearance; no ROS I/O."""
import math,unittest
from pin_nav_core import choose_direction,follow
from live_scan_safety import LiveScan
from navigation_policy import ramp_speed
from robot_geometry import motion_clear


def scan(values=None):
    return LiveScan(values if values is not None else [4.]*720,-math.pi,math.pi/360,
                    .05,20,{'x':0.,'y':0.,'a':0.})


class ReversePolicyTests(unittest.TestCase):
    def test_selection_limit_and_rotation_saving(self):
        pose={'x':0.,'y':0.,'a':0.}
        for distance in (.2,.3,.499,.50):
            self.assertEqual(choose_direction(pose,[[0.,0.],[-distance,0.]]),-1)
        for path in ([[0.,0.],[-.500001,0.]],[[0.,0.],[-.6,0.]],[[0.,0.],[.3,0.]],
                     [[0.,0.],[0.,-.5]],[[0.,0.],[-.2,.3],[-.6,0.]]):
            self.assertEqual(choose_direction(pose,path),1)

    def test_reverse_heading_and_signed_acceleration(self):
        class Clear:
            def segment(self,a,b):return True
        v,w,_,_=follow({'x':0.,'y':0.,'a':0.},[[0.,0.],[-.4,0.]],1,Clear(),.10,-1,.05)
        self.assertEqual(v,-.10);self.assertAlmostEqual(w,0.)
        self.assertAlmostEqual(ramp_speed(-.08,0.,.1),-.01)
        self.assertEqual(ramp_speed(0.,-.08,.1),0.)
        self.assertEqual(ramp_speed(.08,-.08,.1),0.)

    def test_fifty_centimetres_in_either_travel_direction(self):
        for sign in (-1,1):
            self.assertTrue(motion_clear([(sign*.51,0.)],sign*.08,0.)[0])
            self.assertFalse(motion_clear([(sign*.49,0.)],sign*.08,0.)[0])
        self.assertTrue(motion_clear([(-.49,0.)],.08,0.)[0])
        self.assertTrue(motion_clear([(.49,0.)],-.08,0.)[0])
        self.assertTrue(scan().allows(-.08,0.)[0])

    def test_unobserved_rear_is_not_free_and_sides_stay_directional(self):
        values=[4.]*720;values[:25]=[float('nan')]*25;values[-25:]=[float('nan')]*25
        rear_blind=scan(values)
        self.assertTrue(rear_blind.healthy)
        self.assertFalse(rear_blind.direction_clear(-.08)[0])
        self.assertFalse(rear_blind.allows(-.08,0.,known_free=lambda x,y:True)[0])
        self.assertTrue(rear_blind.direction_clear(.08)[0])
        values=[4.]*720;values[180]=.4
        self.assertTrue(scan(values).allows(-.08,0.)[0])


if __name__=='__main__':unittest.main()
