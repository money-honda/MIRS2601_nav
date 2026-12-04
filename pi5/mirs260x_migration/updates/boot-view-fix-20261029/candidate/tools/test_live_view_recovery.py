import ast
import json
from pathlib import Path
import unittest
import sys
from types import SimpleNamespace as NS,ModuleType
from unittest.mock import Mock,patch

import live_view_recovery as recovery

HERE=Path(__file__).resolve().parent
ROOT=Path('/robot')


def streams(raw=True,filtered=True,finite=1000):
    return {'raw':{'fresh':raw,'finite':finite,'scans':3 if raw else 0},
            'filtered':{'fresh':filtered,'finite':finite,'scans':3 if filtered else 0}}


class RecoveryTests(unittest.TestCase):
    def serial(self,links,exists=True,resolved=Path('/dev/ttyUSB2')):
        port=Mock();port.exists.return_value=exists;port.resolve.return_value=resolved.as_posix()
        with patch.object(Path,'iterdir',return_value=list(links)),patch.object(recovery.os,'readlink',side_effect=lambda p:links[p]):
            return recovery.serial_problem(42,port)

    def test_deleted_serial_does_not_reuse_live_process(self):
        self.assertEqual(self.serial({'30':'/dev/ttyUSB1 (deleted)'}),'deleted_serial')

    def test_changed_serial_detected_and_current_serial_reused(self):
        self.assertEqual(self.serial({'30':'/dev/ttyUSB1'}),'serial_changed')
        self.assertIsNone(self.serial({'30':'/dev/ttyUSB2'}))

    def test_missing_usb_is_actionable_without_stopping_any_process(self):
        with self.assertRaisesRegex(RuntimeError,'USB'):
            self.serial({},exists=False)

    def test_closed_serial_is_not_a_healthy_driver(self):
        self.assertEqual(self.serial({}),'serial_not_open')

    def test_repair_requires_ownership_and_stationary_before_stop(self):
        with patch.object(recovery,'serial_problem',return_value='deleted_serial'),patch.object(recovery,'owns',return_value=True),patch.object(recovery,'require_idle') as idle,patch.object(recovery,'stop_owned') as stop:
            self.assertTrue(recovery.repair_deleted_driver(ROOT,42,Mock()))
            idle.assert_called_once_with(ROOT);stop.assert_called_once_with(42,ROOT/'install/sllidar_ros2/lib/sllidar_ros2/sllidar_node')

    def test_running_navigation_blocks_repair_before_ros_or_stop(self):
        with patch.object(recovery,'get_json',return_value={'active':True}):
            with self.assertRaisesRegex(RuntimeError,'走行中'):recovery.require_idle(ROOT)
        with patch.object(recovery,'serial_problem',return_value='deleted_serial'),patch.object(recovery,'owns',return_value=True),patch.object(recovery,'require_idle',side_effect=RuntimeError('blocked')),patch.object(recovery,'stop_owned') as stop:
            with self.assertRaises(RuntimeError):recovery.repair_deleted_driver(ROOT,42,Mock())
            stop.assert_not_called()

    def test_foreign_process_and_pid_reuse_are_never_killed(self):
        with patch.object(recovery,'serial_problem',return_value='deleted_serial'),patch.object(recovery,'owns',return_value=False),patch.object(recovery,'stop_owned') as stop:
            with self.assertRaises(RuntimeError):recovery.repair_deleted_driver(ROOT,42,Mock())
            stop.assert_not_called()
        with patch.object(recovery,'owns',return_value=False),patch.object(recovery.os,'kill') as kill:
            with self.assertRaises(RuntimeError):recovery.stop_owned(42,ROOT/'driver')
            kill.assert_not_called()

    def stationary_probe(self,publishers=0,velocity=0.,deliver=True):
        ros=ModuleType('rclpy');message=ModuleType('geometry_msgs.msg');message.Twist=object
        callbacks=[];node=Mock()
        node.create_subscription.side_effect=lambda cls,topic,cb,qos:callbacks.append(cb)
        node.count_publishers.return_value=publishers
        ros.init=Mock();ros.shutdown=Mock();ros.create_node=Mock(return_value=node)
        def spin(*args,**kwargs):
            if deliver:
                for i in range(5):callbacks[0](NS(linear=NS(x=velocity),angular=NS(z=0.)))
        ros.spin_once=spin
        clock=[0.]
        def now():clock[0]+=.25;return clock[0]
        with patch.dict(sys.modules,{'rclpy':ros,'geometry_msgs.msg':message}),patch.object(recovery,'get_json',return_value={'active':False}),patch.object(recovery.time,'monotonic',side_effect=now):
            recovery.require_idle(ROOT)
        return node

    def test_stationary_gate_accepts_only_observed_zeros(self):
        node=self.stationary_probe();node.destroy_node.assert_called_once()

    def test_stationary_gate_rejects_command_publisher_even_with_zero_output(self):
        with self.assertRaisesRegex(RuntimeError,'停止出力'):self.stationary_probe(publishers=1)

    def test_stationary_gate_rejects_nonzero_output_and_missing_output(self):
        with self.assertRaisesRegex(RuntimeError,'0ではない'):self.stationary_probe(velocity=.1)
        with self.assertRaisesRegex(RuntimeError,'停止出力'):self.stationary_probe(deliver=False)

    def run_recovery(self,states):
        port=Mock();port.exists.return_value=True
        start=Mock();processes=Mock(return_value=[42])
        with patch.object(recovery,'probe_streams',side_effect=states),patch.object(recovery,'require_idle') as idle,patch.object(recovery,'stop_owned') as stop,patch.object(recovery,'ensure_export') as export,patch.object(Path,'write_text'):
            result=recovery.recover_view(ROOT,start,processes,port)
            return result,start,stop,idle,export

    def test_healthy_recovery_never_restarts_driver_or_controller(self):
        result,start,stop,idle,export=self.run_recovery([streams()])
        self.assertTrue(result['ready']);start.assert_called_once_with('lidar')
        stop.assert_not_called();idle.assert_not_called();export.assert_called_once()

    def test_stale_raw_restarts_only_owned_driver_once(self):
        result,start,stop,idle,export=self.run_recovery([streams(False,False),streams()])
        self.assertEqual([c.args for c in start.call_args_list],[('lidar',),('lidar',)])
        stop.assert_called_once_with(42,ROOT/'install/sllidar_ros2/lib/sllidar_ros2/sllidar_node')
        idle.assert_called_once()

    def test_raw_healthy_filter_stale_restarts_only_filter(self):
        result,start,stop,idle,export=self.run_recovery([streams(True,False),streams()])
        self.assertEqual([c.args for c in start.call_args_list],[('lidar',),('filter',)])
        stop.assert_called_once_with(42,ROOT/'tools/scan_self_filter.py',True)

    def test_stale_twice_or_invalid_points_never_claim_success(self):
        for states in ([streams(False,False),streams(False,False)],[streams(finite=0)]):
            port=Mock();port.exists.return_value=True
            with patch.object(recovery,'probe_streams',side_effect=states),patch.object(recovery,'require_idle'),patch.object(recovery,'stop_owned'),patch.object(recovery,'ensure_export') as export:
                with self.assertRaises(RuntimeError):recovery.recover_view(ROOT,Mock(),Mock(return_value=[42]),port)
                export.assert_not_called()

    def test_http_200_without_fresh_scan_projection_is_not_success(self):
        state={'server_name':'live_map_http_readonly','server_time':100.,'map':{},'scan':{},'scan_in_map':{},'scan_received_at':99.,'scan_in_map_received_at':99.}
        self.assertTrue(recovery.export_payload_fresh(state))
        for key,value in (('scan',None),('map',None),('scan_in_map',None),('scan_received_at',0),('scan_in_map_received_at',90.),('server_name','foreign')):
            with self.subTest(key=key):self.assertFalse(recovery.export_payload_fresh({**state,key:value}))

    def test_export_restart_is_readonly_and_owned(self):
        with patch.object(recovery,'wait_export',side_effect=[False,True]),patch.object(recovery,'stop_owned') as stop,patch.object(recovery.subprocess,'run') as run:
            recovery.ensure_export(ROOT,Mock(return_value=[5]))
            stop.assert_called_once_with(5,ROOT/'tools/live_map_http.py',True)
            self.assertEqual(run.call_count,1)

    def test_healthy_export_never_restarts(self):
        with patch.object(recovery,'wait_export',return_value=True),patch.object(recovery,'stop_owned') as stop,patch.object(recovery.subprocess,'run') as run:
            recovery.ensure_export(ROOT,Mock(return_value=[5]));stop.assert_not_called();run.assert_not_called()

    def test_duplicate_export_is_not_killed(self):
        with patch.object(recovery,'stop_owned') as stop:
            with self.assertRaises(RuntimeError):recovery.ensure_export(ROOT,Mock(return_value=[5,6]))
            stop.assert_not_called()

    def test_existing_safety_map_save_and_reset_methods_are_unchanged(self):
        before=json.loads((HERE/'baseline_snapshot.json').read_text(encoding='utf-8'))['files']['mirs_command.py']['text']
        def methods(source):return {n.name:ast.dump(n) for n in ast.parse(source).body if isinstance(n,ast.FunctionDef)}
        old,new=methods(before),methods((HERE/'mirs_command.py').read_text(encoding='utf-8'))
        for name in ('processes','save'):self.assertEqual(old[name],new[name])
        self.assertNotIn('create_publisher',(HERE/'live_view_recovery.py').read_text(encoding='utf-8'))


if __name__=='__main__':unittest.main()
