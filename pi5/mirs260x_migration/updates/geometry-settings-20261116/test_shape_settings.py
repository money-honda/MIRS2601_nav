import sys,unittest,tempfile,json,math
from pathlib import Path
from unittest.mock import patch

ROOT=Path(sys.argv.pop(1)).resolve() if len(sys.argv)>1 and not sys.argv[1].startswith('-') else Path(__file__).parent/'candidate'
sys.path[:0]=[str(ROOT/'tools'),str(ROOT/'tools/camera_approach'),str(ROOT/'updates/gaze-approach-test-20261113')]
import robot_shape_settings as shape
import robot_geometry as geometry
from shape_approach_settings import ShapeApproachSettings
from local_approach_settings import ApproachSettings

class ShapeTests(unittest.TestCase):
    def test_default_preserves_stopping_position(self):
        s=shape.load_settings();self.assertEqual(s.robot_radius_m,.375)
        self.assertEqual(s.human_clearance_m,.625);self.assertEqual(s.stop_center_distance_m,1.)

    def test_outer_clearance_and_stop_threshold(self):
        for radius,gap in [(.375,.5),(.5,.7),(.2,.45),(1.5,3.)]:
            s=shape.ShapeSettings(radius,gap)
            self.assertAlmostEqual(s.clearance(s.stop_center_distance_m),gap)
            settings=ShapeApproachSettings(linear_mps=.1,angular_rps=.4,
                stop_distance_m=s.stop_center_distance_m,reference_distance_m=max(1.5,s.stop_center_distance_m+.1))
            self.assertEqual(settings.stop_distance_m,radius+gap)

    def test_bad_values_fail_closed(self):
        for radius,gap in [(True,.625),(.375,False),(float('nan'),.625),(.375,float('inf')),
                           ('0.375',.625),(-.1,.625),(0,.625),(.375,-.1),(.1,.1),(2,.5),(.375,4.)]:
            with self.subTest(radius=radius,gap=gap),self.assertRaises(ValueError):shape.ShapeSettings(radius,gap)

    def test_missing_invalid_or_unknown_settings_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'settings.json'
            with self.assertRaises(OSError):shape.load_settings(p)
            for value in [{},{'robot_radius_m':.375},{'robot_radius_m':.375,'human_clearance_m':.625,'typo':1},[],None]:
                p.write_text(json.dumps(value),encoding='utf-8')
                with self.assertRaises(ValueError):shape.load_settings(p)

    def test_radius_affects_body_collision_checks(self):
        small=geometry.RobotGeometry(cylinder_radius=.375)
        big=geometry.RobotGeometry(cylinder_radius=.6,width=1.2,length=1.2)
        self.assertTrue(geometry.motion_clear([(.55,0)],0,0,small)[0])
        self.assertFalse(geometry.motion_clear([(.55,0)],0,0,big)[0])

    def test_guard_geometry_mismatch_rejected(self):
        with patch.object(geometry,'geometry_settings_current',return_value=True):
            geometry.require_geometry_match({'geometry_settings_id':geometry.GEOMETRY_SETTINGS_ID})
            for status in [None,{}, {'geometry_settings_id':'old'}]:
                with self.assertRaises(ValueError):geometry.require_geometry_match(status)
        with patch.object(geometry,'geometry_settings_current',return_value=False):
            with self.assertRaises(ValueError):geometry.require_geometry_match({'geometry_settings_id':geometry.GEOMETRY_SETTINGS_ID})

    def test_edit_requires_new_process_settings(self):
        with patch.object(shape,'load_settings',return_value=shape.ShapeSettings(.4,.6)):
            self.assertFalse(shape.settings_current())
        with patch.object(geometry,'load_settings',return_value=shape.ShapeSettings(.4,.6)):
            self.assertFalse(geometry.geometry_settings_current())
        with patch.object(geometry,'load_settings',return_value=shape.ShapeSettings(.375,.7)):
            self.assertTrue(geometry.geometry_settings_current())

    def test_legacy_bounds_and_motion_validation_retained(self):
        with self.assertRaises(ValueError):ApproachSettings(stop_distance_m=.875)
        for kwargs in [{'linear_mps':1.},{'angular_rps':3.},{'stop_distance_m':float('nan')},
                       {'stop_distance_m':.5},{'stop_distance_m':2.,'reference_distance_m':1.5},
                       {'turn_pulse_s':1.}]:
            with self.subTest(kwargs=kwargs),self.assertRaises(ValueError):ShapeApproachSettings(**kwargs)

if __name__=='__main__':unittest.main()
