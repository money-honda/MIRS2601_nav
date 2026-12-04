import ast
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE/'candidate/tools/camera_approach'))
from one_look_track import SurfaceTrack


def surface(distance=1.5,angle=0.):
    return [(distance*math.cos(angle+d),distance*math.sin(angle+d)) for d in (-.02,-.01,0.,.01,.02)]


class TrackingTests(unittest.TestCase):
    def test_single_look_then_no_face_is_required(self):
        track=SurfaceTrack('camera:session','P02',10.,1.5,0.)
        for stamp in (10.,10.1,10.2):track.update(surface(),stamp,stamp+.05)
        track.context('camera:session','P02')
        self.assertFalse(track.status(10.25)['face_required'])
        self.assertEqual(track.frames,3)
        self.assertAlmostEqual(track.status(10.25)['distance_m'],1.5)

    def test_loss_never_reacquires_background(self):
        track=SurfaceTrack('c','P02',10.,1.5,0.);track.update(surface(),10.,10.)
        with self.assertRaises(ValueError):track.update(surface(1.9),10.1,10.1)
        with self.assertRaises(ValueError):track.update(surface(),10.2,10.2)

    def test_ambiguous_reflections_stop(self):
        track=SurfaceTrack('c','P02',10.,1.5,0.)
        with self.assertRaises(ValueError):track.update(surface(1.44)+surface(1.56),10.,10.)

    def test_context_switch_and_reset_are_rejected(self):
        for source,pid in (('other','P02'),('c','P03'),('c',None)):
            track=SurfaceTrack('c','P02',10.,1.5,0.)
            with self.assertRaises(ValueError):track.context(source,pid)

    def test_freshness_replay_and_duplicates(self):
        track=SurfaceTrack('c','P02',10.,1.5,0.);track.update(surface(),10.,10.)
        track.update(surface(),10.,10.1);self.assertEqual(track.frames,1)
        with self.assertRaises(ValueError):track.update(surface(),9.9,10.)
        track=SurfaceTrack('c','P02',10.,1.5,0.)
        with self.assertRaises(ValueError):track.update(surface(),10.,10.6)

    def test_motion_compensation_and_stop_distance(self):
        track=SurfaceTrack('c','P02',10.,1.2,0.)
        for i in range(21):
            distance=1.2-i*.01;stamp=10+i*.1
            track.update(surface(distance),stamp,stamp,linear=.1)
        self.assertLessEqual(track.status(12.)['distance_m'],1.0)


def load_controller():
    path=HERE/'candidate/tools/camera_approach/camera_lidar_navigation.py'
    tree=ast.parse(path.read_text(encoding='utf-8'))
    node=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='CameraLidarApproach')
    node.bases=[]
    env={'SurfaceTrack':SurfaceTrack,'time':NS(monotonic=lambda:10.),'math':math,
         'OBSTACLE_STOP_ENABLED':False,'TransformException':RuntimeError,'RawScanPending':KeyError,
         'Twist':lambda:NS(linear=NS(x=0.),angular=NS(z=0.)),'json':json,
         'RECOGNITION':NS(approach_yaw_deg=30.,approach_pitch_deg=40.)}
    exec(compile(ast.Module(body=[node],type_ignores=[]),str(path),'exec'),env)
    return env['CameraLidarApproach']


class ControllerTests(unittest.TestCase):
    def controller(self):
        c=load_controller().__new__(load_controller())
        c.clock=lambda:10.2;c.sensors_ready=lambda:None
        c.count_publishers=lambda topic:1
        c.config=NS(camera_x_m=.255,camera_y_m=-.005,camera_yaw_deg=0.,cx_px=640.,fx_px=914.,image_width=1280)
        c.one_look=SurfaceTrack('c','P02',10.,1.5,0.)
        # Current packet explicitly has no visible face; initial identity is already locked.
        c.target=NS(source='c',person_id='P02',detected=False,identity_confirmed=False,bbox=None)
        c.settings=NS(max_duration_s=3.,stop_distance_m=1.)
        c.motion_active=False;c.armed=True;c.output=(0.,0.);c.publisher=None
        c.release_at=None;c.requested=(0.,0.);c.started=10.
        c.turn=NS(command=lambda error,stamp,now:(.1,0.))
        return c

    def test_controller_tracks_after_face_turns_away(self):
        c=self.controller()
        self.assertIsInstance(c.person(),tuple)
        for stamp in (10.,10.1,10.2):
            scan=NS(header=NS(stamp=NS(sec=10,nanosec=round((stamp-10)*1e9))))
            c.scans=[(scan,10.)]
            c.verified_scan=lambda scan:(NS(points=surface()),{})
            c.control_one_look()
        self.assertEqual(c.state,'preview');self.assertIsNone(c.publisher)
        c.count_publishers=lambda topic:2
        with self.assertRaises(ValueError):c.person()
        c.count_publishers=lambda topic:1
        c.target.person_id='P03'
        with self.assertRaises(ValueError):c.person()

    def test_stop_distance_and_time_limit_zero_output(self):
        c=self.controller();c.one_look=SurfaceTrack('c','P02',10.,1.,0.)
        c.scans=[(NS(header=NS(stamp=NS(sec=10,nanosec=200000000))),10.)]
        c.verified_scan=lambda scan:(NS(points=surface(1.)),{})
        c.control_one_look();self.assertFalse(c.armed);self.assertEqual(c.output,(0.,0.))
        c=self.controller();c.motion_active=True;c.started=6.
        c.control_one_look();self.assertFalse(c.armed);self.assertEqual(c.output,(0.,0.))

    def test_first_look_must_still_be_fresh_and_identified(self):
        c=self.controller();c.armed=False;c.visual=None
        c.target.valid=lambda *args:(_ for _ in ()).throw(ValueError('No fresh identified face'))
        response=NS(success=None,message=None)
        c.preview(None,response)
        self.assertFalse(response.success);self.assertIsNone(c.one_look);self.assertFalse(c.armed)


if __name__=='__main__':unittest.main(verbosity=2)
