from pathlib import Path
import sys,unittest
from types import SimpleNamespace as NS
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
import test_one_look as base
from one_look_track import SurfaceTrack
from local_approach_settings import ApproachSettings

class UntilDistanceTests(unittest.TestCase):
    def test_optional_limit_and_invalid_values(self):
        self.assertIsNone(ApproachSettings().max_duration_s)
        self.assertEqual(ApproachSettings(max_duration_s=3.).max_duration_s,3.)
        for value in (0.,-1.,float('nan'),True):
            with self.assertRaises(ValueError):ApproachSettings(max_duration_s=value)

    def test_track_continues_beyond_eight_seconds_with_fresh_data(self):
        t=SurfaceTrack('c','P02',10.,1.5,0.)
        for i in range(151):t.update(base.surface(),10+i*.1,10+i*.1)
        self.assertEqual(t.frames,151)

    def controller(self,distance=1.2):
        c=base.ControllerTests().controller();c.clock=lambda:20.
        c.one_look=SurfaceTrack('c','P02',10.,distance,0.)
        for stamp in (19.8,19.9,20.):c.one_look.update(base.surface(distance),stamp,20.)
        c.scans=[(NS(header=NS(stamp=NS(sec=20,nanosec=0))),10.)]
        c.verified_scan=lambda scan:(NS(points=base.surface(distance)),{})
        c.settings=NS(max_duration_s=None,stop_distance_m=1.,linear_mps=.1)
        c.started=0.;c.motion_active=True;c.observer_heartbeat_at=10.
        c.progress_at=10.;c.progress_range=1.5
        c.published=[]
        c.publisher=NS(get_subscription_count=lambda:1,publish=lambda m:c.published.append((m.linear.x,m.angular.z)))
        return c

    def test_output_continues_after_three_and_eight_seconds(self):
        c=self.controller();c.control_one_look()
        self.assertTrue(c.motion_active);self.assertEqual(c.published[-1],(.1,0.))

    def test_one_metre_finishes_with_zero(self):
        c=self.controller(1.);c.control_one_look()
        self.assertFalse(c.motion_active);self.assertEqual(c.state,'arrived');self.assertEqual(c.published[-1],(0.,0.))

    def test_no_progress_and_supervisor_loss_are_rejected(self):
        c=self.controller(1.5);c.progress_at=1.
        with self.assertRaisesRegex(ValueError,'8秒'):c.control_one_look()
        c=self.controller();c.observer_heartbeat_at=0.
        with self.assertRaisesRegex(ValueError,'接続'):c.control_one_look()

    def test_start_service_accepts_no_time_limit(self):
        c=self.controller();c.one_look.created=19.9;c.publisher=None
        c.enable_motion=True
        c.armed=True;c.state='preview';c.lidar_stamp=20.;c.lidar_range=1.5
        c.create_publisher=lambda *args:NS(publish=lambda m:None)
        c.start.__func__.__globals__['TurnPulse']=lambda settings:NS()
        response=c.start(None,NS(success=False,message=''))
        self.assertTrue(response.success,response.message)
        self.assertIn('until 1 m',response.message)

if __name__=='__main__':unittest.main(verbosity=2)
