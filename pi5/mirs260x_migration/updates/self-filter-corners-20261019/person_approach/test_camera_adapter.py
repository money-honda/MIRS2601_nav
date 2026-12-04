import ast
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch
from camera_target_output import TargetOutput
from camera_runner import DetectorHooks, instrument
from person_target import Configuration
from person_target_bridge import PacketReader
from synthetic_scene import camera_packet


class CameraTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent)
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name)/'target.json'
        self.writer = TargetOutput(self.path)

    def test_output_contains_current_validity_not_biometric_embeddings(self):
        packet = self.writer.write(stamp=100., identity_stamp=100., person_id='7', bbox=[300, 80, 40, 50],
                                   image_width=640, image_height=480, detected=True, identity_confirmed=True)
        self.assertEqual(json.loads(self.path.read_text()), packet)
        self.assertNotIn('embedding', packet); self.assertNotIn('image', packet)
        reader = PacketReader(self.path)
        self.assertEqual(reader.read(100.1)['stamp'], 100.)
        self.assertIsNone(reader.read(100.2))
        with self.assertRaises(ValueError): reader.read(101.)

    def hook_state(self, confirmed=True):
        return {'id_tracker': NS(_best_match=lambda e:(7 if confirmed else 8, .99), sim_threshold=.5, _pending_count=0),
                'emb': [1., 0.], 'fid': 7, 'frame_count': 1, 'id_backend': 'deepface', 'frame_w': 640,
                'frame_h': 480, 'face_present': True, 'FACE_ID_EVERY': 2,
                'result': NS(facial_transformation_matrixes=[[1]]),
                'matrix_to_euler': lambda m:(10., 15., 0.), 'now': 100., 'last_bbox': [300, 80, 40, 50]}

    def test_same_frame_identity_and_head_angles_are_forwarded(self):
        hooks = DetectorHooks(self.writer); state = self.hook_state()
        hooks.identity(state); hooks.frame(state)
        packet = json.loads(self.path.read_text())
        self.assertTrue(packet['identity_confirmed']); self.assertEqual(packet['head_yaw_deg'], 15.)
        self.assertEqual(packet['head_pitch_deg'], 10.); self.assertEqual(packet['stamp'], 100.)

    def test_hysteresis_old_id_is_not_confirmed_for_new_person(self):
        hooks = DetectorHooks(self.writer); state = self.hook_state(False)
        hooks.identity(state); hooks.frame(state)
        self.assertFalse(json.loads(self.path.read_text())['identity_confirmed'])

    def test_landmark_only_identity_cannot_authorize_approach(self):
        hooks = DetectorHooks(self.writer); state = self.hook_state(); state['id_backend'] = 'landmark'
        hooks.identity(state); hooks.frame(state)
        self.assertFalse(json.loads(self.path.read_text())['identity_confirmed'])

    def test_unanalysed_frame_cannot_relabel_new_bbox_with_old_id(self):
        hooks = DetectorHooks(self.writer); state = self.hook_state()
        hooks.identity(state); hooks.frame(state)
        original = self.path.read_bytes()
        state['frame_count'] = 3; state['last_bbox'] = [500, 80, 40, 50]; state['now'] = 100.2
        hooks.frame(state)
        self.assertEqual(self.path.read_bytes(), original)
        state['frame_count'] = 4
        with patch('camera_target_output.time.time', return_value=100.3): hooks.frame(state)
        self.assertFalse(json.loads(self.path.read_text())['detected'])

    def test_face_loss_immediately_invalidates_packet(self):
        hooks = DetectorHooks(self.writer); state = self.hook_state(); state['face_present'] = False
        with patch('camera_target_output.time.time', return_value=100.): hooks.frame(state)
        self.assertFalse(json.loads(self.path.read_text())['detected'])

    def test_read_only_source_hooks_compile_without_importing_ml(self):
        source = Path(__file__).resolve().parent.parent/'mental-detect-reference-20261017/peroson_detect.py'
        if not source.exists(): self.skipTest('Reference is not included in release package')
        before = source.read_bytes()
        tree = instrument(before.decode('utf-8-sig'), str(source))
        compile(tree, str(source), 'exec')
        self.assertEqual(source.read_bytes(), before)
        calls = [n.func.id for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name)]
        self.assertEqual(calls.count('__mirs_camera_identity'), 1)
        self.assertEqual(calls.count('__mirs_camera_frame'), 1)
        with self.assertRaises(ValueError): instrument('def main(): pass')

    def test_bridge_never_refreshes_old_frame_timestamps(self):
        self.path.write_text(json.dumps(camera_packet(100., Configuration())))
        reader = PacketReader(self.path); packet = reader.read(100.2)
        self.assertEqual(packet['stamp'], 100.)
        with self.assertRaises(ValueError): reader.read(100.6)
        data = camera_packet(100., Configuration(), seq=100001)
        self.path.write_text(json.dumps(data)); self.assertEqual(reader.read(100.3)['seq'], 100001)


if __name__ == '__main__': unittest.main()
