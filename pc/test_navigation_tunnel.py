import importlib.util,stat,unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch,MagicMock
spec=importlib.util.spec_from_file_location('navigation_tunnel',Path(__file__).with_name('start-navigation-tunnel.py'))
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)

class TunnelTests(unittest.TestCase):
    def test_existing_port_needs_no_ssh(self):
        with patch.object(module,'tunnel_ready',return_value=True),patch.object(module.subprocess,'run') as run:
            self.assertTrue(module.ensure_tunnel());run.assert_not_called()
    def test_expired_master_falls_back_to_authenticated_master(self):
        live=MagicMock();live.__str__.return_value='/tmp/mirs2601-codex-live';live.stat.return_value=SimpleNamespace(st_mode=stat.S_IFSOCK,st_mtime=1)
        commands=[]
        def run(args,**kwargs):
            commands.append(args)
            return SimpleNamespace(returncode=0 if args[2]==str(live) else 1)
        with patch.dict(module.os.environ,{'MIRS_SSH_CONTROL':'/tmp/expired'}),patch.object(module,'tunnel_ready',return_value=False),patch.object(module.Path,'glob',return_value=[live]),patch.object(module.subprocess,'run',side_effect=run):
            self.assertTrue(module.ensure_tunnel())
            self.assertTrue(any('forward' in args for args in commands))
            self.assertTrue(all('-O' in args for args in commands)) # No new login/password prompt.
if __name__=='__main__':unittest.main()
