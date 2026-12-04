import io,unittest
from pathlib import Path
from unittest.mock import patch,Mock
import reset_map

class ResetTests(unittest.TestCase):
    def test_save_failure_preserves_running_map(self):
        with patch.object(reset_map,'mapping_group',return_value=123),patch.object(reset_map,'wait_idle'),patch.object(reset_map.urllib.request,'urlopen',return_value=io.BytesIO(b'{"ok":true}')),patch.object(reset_map.os,'killpg',create=True) as kill:
            save=Mock(side_effect=RuntimeError('save failed'));start=Mock()
            with self.assertRaises(RuntimeError):reset_map.reset_map(Path('/test'),save,start)
            kill.assert_not_called();start.assert_not_called()
    def test_stop_failure_preserves_running_map(self):
        with patch.object(reset_map,'mapping_group',return_value=123),patch.object(reset_map.urllib.request,'urlopen',side_effect=OSError('offline')),patch.object(reset_map.os,'killpg',create=True) as kill:
            save=Mock();start=Mock()
            with self.assertRaises(RuntimeError):reset_map.reset_map(Path('/test'),save,start)
            save.assert_not_called();kill.assert_not_called();start.assert_not_called()
if __name__=='__main__':unittest.main()
