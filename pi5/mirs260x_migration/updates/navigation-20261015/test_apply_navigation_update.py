import hashlib,json,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
import apply_navigation_update_20261015 as update


class ApplyTests(unittest.TestCase):
    def fixture(self,base):
        root=base/'project';payload=base/'payload'
        (root/'tools').mkdir(parents=True);payload.mkdir()
        firmware=root/'firmware/mirs_esp_pio/src';firmware.mkdir(parents=True)
        (firmware/'main.cpp').write_text('subscribe("/cmd_vel_safe");')
        for name in update.PI_FILES:
            (payload/name).write_text('version = 2\n');(root/'tools'/name).write_text('version = 1\n')
        hashes={name:hashlib.sha256((payload/name).read_bytes()).hexdigest() for name in update.PI_FILES}
        (payload/'navigation-update-manifest.json').write_text(json.dumps({'sha256':hashes}))
        return root,payload

    def test_backup_and_update(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as tmp:
            root,payload=self.fixture(Path(tmp))
            with patch.object(update,'PAYLOAD',payload):backup=update.apply_files(root)
            for name in update.PI_FILES:
                self.assertEqual((root/'tools'/name).read_text(),'version = 2\n')
                self.assertEqual((backup/name).read_text(),'version = 1\n')

    def test_checksum_failure_does_not_edit(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as tmp:
            root,payload=self.fixture(Path(tmp));(payload/update.PI_FILES[-1]).write_text('changed = True')
            with patch.object(update,'PAYLOAD',payload),self.assertRaises(RuntimeError):update.apply_files(root)
            self.assertFalse((root/'backups').exists())
            self.assertEqual((root/'tools'/update.PI_FILES[0]).read_text(),'version = 1\n')

    def test_write_failure_rolls_back(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as tmp:
            root,payload=self.fixture(Path(tmp));replace=update.os.replace
            def fail(src,dst):
                if Path(dst).name==update.PI_FILES[2]:raise OSError('simulated write failure')
                return replace(src,dst)
            with patch.object(update,'PAYLOAD',payload),patch.object(update.os,'replace',side_effect=fail),self.assertRaises(OSError):update.apply_files(root)
            for name in update.PI_FILES:self.assertEqual((root/'tools'/name).read_text(),'version = 1\n')


if __name__=='__main__':unittest.main()
