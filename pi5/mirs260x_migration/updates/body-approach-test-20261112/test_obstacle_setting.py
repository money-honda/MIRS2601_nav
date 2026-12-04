import unittest
from test_policy import guard_problem

class ObstacleSwitchTests(unittest.TestCase):
    def guard(self,**kw):return dict(dict(latched=False,scan_age_s=.05,scan_health_source='verified_raw',scan_reason='clear'),**kw)
    def test_on_rejects_obstacle(self):
        g=self.guard();g['scan_reason']='front_obstacle'
        self.assertIsNotNone(guard_problem(g,True))
    def test_off_accepts_obstacle(self):
        g=self.guard();g['scan_reason']='front_obstacle'
        self.assertIsNone(guard_problem(g,False))
    def test_clear_accepted(self):
        for enabled in (True,False):self.assertIsNone(guard_problem(self.guard(),enabled))
    def test_off_still_rejects_sensor_faults(self):
        for field,value in [('latched',True),('scan_age_s',1.),('scan_age_s',float('nan')),
                            ('scan_health_source','unverified'),('scan_reason','insufficient_scan')]:
            g=self.guard();g[field]=value
            self.assertIsNotNone(guard_problem(g,False))
        self.assertIsNotNone(guard_problem(None,False))

if __name__=='__main__':unittest.main()
