import unittest
from unittest.mock import Mock,patch
from test_motion_settings import nav,config,policy

class TimeoutMessageTests(unittest.TestCase):
    def test_stall_message_uses_actual_seconds(self):
        for seconds in (8.,120.):
            with config(False),patch.object(policy,'STALL_TIMEOUT',seconds):
                r=nav();r.progress_at=100.-seconds;r.finish=Mock();r.control()
                r.finish.assert_called_once()
                self.assertIn(f'{seconds:g}秒間',r.finish.call_args.args[1])
                self.assertEqual(r.publisher.values,[])
    def test_goal_time_message_uses_actual_seconds(self):
        for seconds in (20.,1200.):
            with config(False),patch.object(policy,'MAX_GOAL_TIME',seconds):
                r=nav();r.started=100.-seconds-.1
                with self.assertRaisesRegex(ValueError,f'{seconds:g}秒'):r.control()
                self.assertEqual(r.publisher.values,[])

if __name__=='__main__':unittest.main(verbosity=2)
