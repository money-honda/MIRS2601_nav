"""Exercise actual controller stop decisions without constructing a ROS node."""
import sys,time,unittest
from pathlib import Path
from types import SimpleNamespace as NS
ROOT=Path(sys.argv.pop(1)).resolve() if len(sys.argv)>1 and not sys.argv[1].startswith('-') else Path('/home/mirs2601/mirs260x_migration')
LIVE=Path('/home/mirs2601/mirs260x_migration')
sys.path[:0]=[str(ROOT/'updates/gaze-approach-test-20261113'),str(ROOT/'tools/camera_approach'),str(ROOT/'tools'),str(LIVE/'updates/gaze-approach-test-20261113'),str(LIVE/'tools/camera_approach'),str(LIVE/'tools')]
from controller import GazeApproach
from shape_approach_settings import ShapeApproachSettings

class ControllerStandoffTests(unittest.TestCase):
    def check_distance(self,threshold,distance,moving):
        # Avoid Node.__init__: no ROS node, service, publisher or motor command.
        obj=GazeApproach.__new__(GazeApproach)
        obj.settings=ShapeApproachSettings(linear_mps=.1,angular_rps=.4,
            stop_distance_m=threshold,reference_distance_m=max(1.5,threshold+.1))
        obj.clock=lambda:100.;obj.sensors_ready=lambda:None;obj.person=lambda:None
        obj.motion_active=moving;obj.started=time.monotonic();obj.observer_heartbeat_at=time.monotonic()
        obj.one_look=NS(created=100.,last_stamp=None,frames=0,update=lambda *a,**k:{'distance_m':distance})
        stamp=NS(sec=100,nanosec=0);scan=NS(header=NS(stamp=stamp))
        obj.scans=[(scan,time.monotonic())];obj.verified_scan=lambda _: (NS(points=[]),None)
        obj.output=(0.,0.);obj.progress_range=None;obj.progress_at=time.monotonic()
        finished=[];zeros=[]
        obj.finish=lambda state,message:finished.append(state);obj.zero=lambda:zeros.append(True)
        obj.control_one_look()
        return finished,zeros

    def test_changed_thresholds_stop_at_boundary(self):
        for threshold in [.875,1.,1.2,2.]:
            for moving in [False,True]:
                for delta in [-.001,0.]:
                    with self.subTest(threshold=threshold,moving=moving,delta=delta):
                        finished,_=self.check_distance(threshold,threshold+delta,moving)
                        self.assertEqual(finished,['arrived' if moving else 'at_standoff'])

    def test_above_threshold_does_not_report_arrival(self):
        for threshold in [.875,1.,1.2,2.]:
            for moving in [False,True]:
                finished,zeros=self.check_distance(threshold,threshold+.001,moving)
                self.assertEqual(finished,[]);self.assertEqual(zeros,[True])

if __name__=='__main__':unittest.main()
