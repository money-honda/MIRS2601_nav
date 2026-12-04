import io,sys,unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock,patch
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'candidate/tools'))
import view_startup as boot
import live_view_recovery as recovery

NAMES={'guard':'front_obstacle_stop.py','agent':'micro_ros_agent','lidar':'sllidar_node','map':'async_slam_toolbox_node','nav':'pin_navigation.py'}

class BootTests(unittest.TestCase):
    def prepare(self,running,start=None):
        start=start or Mock();proc=lambda name:[1] if name in running else []
        port=Mock();port.exists.return_value=True
        with patch.object(boot,'require_quiet_boot') as quiet,patch.object(recovery,'require_idle') as idle,patch.object(recovery,'recover_view',return_value={'ready':True}) as recover:
            result=boot.prepare_view(Path('/robot'),start,proc,port)
            return result,start,quiet,idle,recover
    def test_cold_view_starts_full_stack_in_order(self):
        result,start,quiet,idle,recover=self.prepare(set())
        self.assertEqual([c.args[0] for c in start.call_args_list],['guard','agent','lidar','map','nav'])
        quiet.assert_called_once();idle.assert_called_once();recover.assert_called_once()
        self.assertTrue(result['ready'])
    def test_view_before_mapping_supplies_missing_map_and_nav(self):
        result,start,quiet,idle,_=self.prepare({'front_obstacle_stop.py','micro_ros_agent','sllidar_node'})
        self.assertEqual([c.args[0] for c in start.call_args_list],['map','nav'])
        quiet.assert_not_called();idle.assert_called_once()
    def test_healthy_stack_is_preserved_even_during_motion(self):
        result,start,quiet,idle,recover=self.prepare(set(NAMES.values()))
        start.assert_not_called();quiet.assert_not_called();idle.assert_not_called()
        self.assertEqual(result['boot_started'],[])
    def test_active_stack_blocks_missing_component_start(self):
        start=Mock();port=Mock();port.exists.return_value=True
        with patch.object(recovery,'require_idle',side_effect=RuntimeError('active')),patch.object(recovery,'recover_view') as recover:
            with self.assertRaises(RuntimeError):boot.prepare_view(Path('/robot'),start,lambda n:[1] if n!='pin_navigation.py' else [],port)
            start.assert_not_called();recover.assert_not_called()
    def test_missing_guard_blocks_foreign_motion_before_start(self):
        start=Mock();port=Mock();port.exists.return_value=True
        with patch.object(boot,'require_quiet_boot',side_effect=RuntimeError('foreign command')):
            with self.assertRaises(RuntimeError):boot.prepare_view(Path('/robot'),start,lambda n:[],port)
            start.assert_not_called()
    def test_duplicate_component_is_rejected_before_any_start(self):
        start=Mock()
        with self.assertRaises(RuntimeError):boot.prepare_view(Path('/robot'),start,lambda n:[1,2],Mock())
        start.assert_not_called()
    def test_usb_delayed_then_ready_without_restarting_anything(self):
        port=Mock();port.exists.side_effect=[False,False,True]
        with patch.object(boot.time,'sleep') as sleep:boot.wait_usb(port)
        self.assertEqual(sleep.call_count,2)
    def test_usb_missing_is_not_claimed_as_ready(self):
        port=Mock();port.exists.return_value=False
        with patch.object(boot.time,'monotonic',side_effect=[0.,21.]):
            with self.assertRaisesRegex(RuntimeError,'USB'):boot.wait_usb(port)
    def test_partial_map_error_does_not_kill_or_reset_existing_map(self):
        start=Mock(side_effect=RuntimeError('partial mapping'))
        with self.assertRaisesRegex(RuntimeError,'partial'):self.prepare({'front_obstacle_stop.py','micro_ros_agent','sllidar_node'},start)
        self.assertEqual([c.args[0] for c in start.call_args_list],['map'])
    def test_session_retries_preparation_and_keeps_stdin_channel(self):
        with patch.object(boot.subprocess,'run',side_effect=[NS(returncode=1),NS(returncode=0)]) as run,patch.object(boot.time,'sleep') as sleep,patch.object(boot.sys,'stdin',NS(buffer=io.BytesIO(b'\n'))):
            boot.run_view_session(Path('/robot'))
        self.assertEqual(run.call_count,2);sleep.assert_called_once_with(5)
        self.assertEqual(run.call_args.args[0][-1],'prepare-view')
        self.assertEqual(run.call_args.kwargs['stdin'],boot.subprocess.DEVNULL)
    def test_failed_preparation_still_keeps_forward_until_stdin_eof(self):
        reader=Mock();reader.read.side_effect=[b'x',b'']
        with patch.object(boot.subprocess,'run',return_value=NS(returncode=1)) as run,patch.object(boot.time,'sleep'),patch.object(boot.sys,'stdin',NS(buffer=reader)):
            boot.run_view_session(Path('/robot'))
        self.assertEqual(run.call_count,3);self.assertEqual(reader.read.call_count,2)
    def test_session_timeout_is_bounded_and_does_not_hold_command_lock(self):
        with patch.object(boot.subprocess,'run',side_effect=boot.subprocess.TimeoutExpired('prepare',120)) as run,patch.object(boot.time,'sleep'),patch.object(boot.sys,'stdin',NS(buffer=io.BytesIO())):
            boot.run_view_session(Path('/robot'))
        self.assertEqual(run.call_count,3)
        source=(ROOT/'candidate/tools/mirs_command.py').read_text(encoding='utf-8')
        self.assertLess(source.index("if args.command=='view-session'"),source.index("with (ROOT/'logs/mirs-command.lock')"))

if __name__=='__main__':unittest.main(verbosity=2)
