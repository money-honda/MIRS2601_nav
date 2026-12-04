"""Actual guard tick with deterministic I/O; no DDS or physical publishers."""
import json,math,unittest
from types import SimpleNamespace as NS
from unittest.mock import patch
from geometry_msgs.msg import Twist
from builtin_interfaces.msg import Time
from front_obstacle_stop import FrontStop
import front_obstacle_stop as implementation
from front_obstacle_logic import StopGate


class Capture:
    def __init__(self):self.last=None
    def publish(self,msg):self.last=msg


class Guard(FrontStop):
    def __init__(self):
        self.now=100.;self.command=Twist();self.command_at=100.;self.scan_at=0.
        self.clear=False;self.reason='no_scan';self.nearest=None;self.gate=StopGate()
        self.pending=None;self.points=[];self.healthy=False;self.live=None
        self.output=Capture();self.status=Capture()
        tf=NS(transform=NS(translation=NS(x=0.,y=0.,z=0.),rotation=NS(x=0.,y=0.,z=0.,w=1.)))
        self.buffer=NS(lookup_transform=lambda *args:tf)
    def get_clock(self):return NS(now=lambda:NS(nanoseconds=int(self.now*10**9)))
    def endpoints(self):return True
    def sample(self,hit=None,scans=True,speed=.5,rear_hit=None,rear_blind=False):
        self.command.linear.x=speed;self.command_at=self.now
        if scans:
            values=[4.]*720
            if hit is not None:values[360]=hit
            if rear_hit is not None:values[0]=rear_hit
            if rear_blind:values[:25]=[float('nan')]*25;values[-25:]=[float('nan')]*25
            self.pending=(NS(header=NS(frame_id='laser',stamp=Time(sec=int(self.now),nanosec=int((self.now%1)*10**9))),
                             ranges=values,angle_min=-math.pi,angle_increment=math.pi/360,
                             range_min=.05,range_max=20.),self.now)
        with patch.object(implementation.time,'monotonic',return_value=self.now):self.tick()
        self.now+=.1
        return self.output.last.linear.x,json.loads(self.status.last.data)


class GuardTests(unittest.TestCase):
    def test_rear_clearance_and_missing_rear_data_stop_reverse(self):
        guard=Guard();self.assertEqual(guard.sample(speed=-.08)[0],-.08)
        self.assertEqual(guard.sample(speed=-.08,rear_hit=.49)[0],0.)
        guard=Guard();self.assertEqual(guard.sample(speed=-.08,rear_blind=True)[0],0.)

    def test_independent_speed_ceiling_and_two_metre_slowdown(self):
        guard=Guard();v,status=guard.sample()
        self.assertEqual(v,.2);self.assertEqual(status['policy_version'],4)
        self.assertEqual(status['max_linear_speed_mps'],.2)
        v,status=guard.sample(hit=1.8)
        self.assertEqual(v,.08);self.assertFalse(status['latched'])
        v,status=guard.sample(hit=.5)
        self.assertEqual(v,0.);self.assertFalse(status['latched'])
        for _ in range(5):self.assertEqual(guard.sample()[0],0.)
        resumed=[guard.sample()[0] for _ in range(2)]
        self.assertEqual(resumed[-1],.2)

    def test_scan_loss_stops_and_latches_even_at_high_speed(self):
        guard=Guard();self.assertEqual(guard.sample()[0],.2)
        guard.now+=.6
        v,status=guard.sample(scans=False)
        self.assertEqual(v,0.);self.assertTrue(status['latched'])
        self.assertEqual(guard.sample()[0],0.)


if __name__=='__main__':unittest.main()
