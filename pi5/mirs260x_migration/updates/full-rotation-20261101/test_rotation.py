"""Exercise the real gateway without ROS initialization or motor endpoints."""
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(Path('/home/mirs2601/mirs260x_migration/tools')))
sys.path.insert(0,str(HERE/'candidate/tools'))
from timed_rotation import TimedRotation
import pin_navigation as gateway


class Publisher:
    def __init__(self):self.commands=[]
    def publish(self,msg):self.commands.append((msg.linear.x,msg.angular.z))
    def get_subscription_count(self):return 1


class RotationTests(unittest.TestCase):
    def test_complete_and_no_restart(self):
        r=TimedRotation(-360,1.)
        self.assertAlmostEqual(r.duration,2*math.pi)
        self.assertEqual(r.command(100),-1.)
        for i in range(1,63):self.assertEqual(r.command(100+i*.1),-1.)
        self.assertEqual(r.command(106.3),0.)
        self.assertEqual(r.command(200),0.)
    def test_bounds_direction_and_delay(self):
        for d in (0,361,-361,True,float('nan'),float('inf'),'360'):
            with self.assertRaises(ValueError):TimedRotation(d,1.)
        for w in (0,2,float('nan'),.1):
            with self.assertRaises(ValueError):TimedRotation(360,w)
        self.assertEqual(TimedRotation(360,1.).command(10),1.)
        r=TimedRotation(-360,1.);r.command(10)
        with self.assertRaises(ValueError):r.command(10.3)
        self.assertEqual(r.command(10.4),0.)
    def node(self):
        n=object.__new__(gateway.PinNavigation)
        n.publisher=None;n.finish_at=None;n.plan=None;n.rotation=None;n.rotation_report=None
        n.pose={'x':0.,'y':0.,'a':0.};n.localized_pose=dict(n.pose)
        n.ready=lambda:dict(n.pose);n.count_publishers=lambda _:0
        n.turn=gateway.StagedTurn();n.turn_stop_ns=None
        n.turn_scan_ready=lambda:type('Live',(),{'allows':lambda *a:(True,'clear')})()
        n.create_publisher=lambda *a:Publisher()
        return n
    def test_preview_start_nominal_done_zero(self):
        n=self.node()
        with patch.object(gateway.time,'monotonic',return_value=10.):
            p=n.dispatch('preview',{'rotation_deg':-360})
            self.assertIsNone(n.publisher)
            result=n.dispatch('start',{'plan_id':p['plan_id']})
        self.assertTrue(result['ok']);self.assertEqual(n.publisher.commands,[(0.,0.)])
        n.count_publishers=lambda _:1
        for i in range(64):
            now=11.+i*.1
            n.heartbeat_at=now;n.seq=i
            with patch.object(gateway.time,'monotonic',return_value=now):n.control()
        self.assertEqual(n.state,'rotation_complete')
        self.assertFalse(n.active());self.assertEqual(n.publisher.commands[-1],(0.,0.))
        self.assertTrue(all(v==0. and w in (-1.,0.) for v,w in n.publisher.commands))
        self.assertIsNone(n.run_id);self.assertIsNone(n.lease)
    def test_failure_paths_zero_and_invalidate_lease(self):
        for failure in ('heartbeat','scan','duplicate','subscriber','delay','obstacle'):
            n=self.node()
            with patch.object(gateway.time,'monotonic',return_value=10.):
                p=n.dispatch('preview',{'rotation_deg':-360});n.dispatch('start',{'plan_id':p['plan_id']})
            n.count_publishers=lambda _:1;n.seq=1;n.heartbeat_at=11.
            with patch.object(gateway.time,'monotonic',return_value=11.):n.control()
            if failure=='heartbeat':n.heartbeat_at=0.
            if failure=='scan':n.turn_scan_ready=lambda:(_ for _ in ()).throw(ValueError('stale scan'))
            if failure=='duplicate':n.count_publishers=lambda _:2
            if failure=='subscriber':n.publisher.get_subscription_count=lambda:2
            if failure=='obstacle':n.turn_scan_ready=lambda:type('Live',(),{'allows':lambda *a:(False,'obstacle')})()
            now=11.4 if failure=='delay' else 11.1
            with patch.object(gateway.time,'monotonic',return_value=now),patch.object(gateway,'OBSTACLE_STOP_ENABLED',failure=='obstacle'):
                # The production tick catches and finishes all control errors.
                try:n.control()
                except Exception as e:n.finish('error',str(e))
                else:self.fail(failure+' did not stop')
            self.assertFalse(n.active());self.assertEqual(n.publisher.commands[-1],(0.,0.))
            self.assertIsNone(n.lease)
    def test_stop_and_bad_plan(self):
        n=self.node()
        with patch.object(gateway.time,'monotonic',return_value=10.):
            with self.assertRaises(ValueError):n.dispatch('preview',{'rotation_deg':-360,'x':0})
            p=n.dispatch('preview',{'rotation_deg':-360})
            with self.assertRaises(ValueError):n.dispatch('start',{'plan_id':'bad'})
            n.dispatch('start',{'plan_id':p['plan_id']})
            n.dispatch('stop',{})
        self.assertEqual(n.publisher.commands[-1],(0.,0.));self.assertFalse(n.active())


if __name__=='__main__':unittest.main(verbosity=2)
