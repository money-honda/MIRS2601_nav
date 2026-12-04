import math,sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent/'candidate/tools'))
from stopped_mapping_core import StoppedMapping
from stopped_mapping_settings import SETTINGS_ID

def diagnostic(left=0.,right=0.,enabled=False):
    d=[0.]*13;d[5]=d[10]=d[11]=1.;d[12]=float(enabled)
    d[3]=left/300.;d[4]=right/300.;d[6]=left;d[7]=right;d[8]=abs(left);d[9]=abs(right)
    return d
def feed(model,now,left=0.,right=0.,safe=(0.,0.)):
    model.safe_sample(safe,now);model.diagnostic(diagnostic(left,right,model.use_encoders),now)

class StoppedTests(unittest.TestCase):
    def test_still_window_and_whole_scan(self):
        m=StoppedMapping()
        for i in range(11):feed(m,i*.1)
        self.assertFalse(m.admit(.49,.55,1.)[0])
        self.assertTrue(m.admit(.6,.7,1.)[0])
        self.assertEqual(m.admit(.85,.95,1.)[1],'holding_scan')
    def test_no_moving_scan_and_no_backlog_after_stop(self):
        m=StoppedMapping()
        for i in range(11):feed(m,i*.1,30,30,(.1,0))
        self.assertFalse(m.admit(.7,.8,1.)[0])
        for i in range(11,21):feed(m,i*.1)
        self.assertFalse(m.admit(.9,1.,2.)[0])
        self.assertTrue(m.admit(1.7,1.8,2.)[0])
    def test_fresh_both_zero_required(self):
        m=StoppedMapping();feed(m,0)
        self.assertEqual(m.admit(.5,.6,1.)[1],'stale_output')
        for i in range(11):feed(m,2+i*.1,30,30,(0,0))
        self.assertFalse(m.admit(2.7,2.8,3.)[0])
        for i in range(11):feed(m,4+i*.1,0,0,(.1,0))
        self.assertFalse(m.admit(4.7,4.8,5.)[0])
    def test_actual_pwm_predicts_forward_not_target(self):
        m=StoppedMapping(initial_yaw=0)
        for i in range(21):feed(m,i*.05,30,30,(.3,0))
        self.assertAlmostEqual(m.x,.1,places=6);self.assertAlmostEqual(m.y,0)
        self.assertAlmostEqual(m.v,.1);self.assertGreater(m.position_variance,.0025)
    def test_right_turn_measurement_and_zero_translation(self):
        m=StoppedMapping(initial_yaw=0)
        for i in range(126):feed(m,i*.05,60,-60,(0,-1))
        self.assertAlmostEqual(m.a,-6.25*(343.5/360.))
        self.assertEqual(m.x,0.);self.assertEqual(m.y,0.)
    def test_stop_and_watchdog_do_not_run_prediction_forever(self):
        m=StoppedMapping(initial_yaw=0);feed(m,0,30,30,(.1,0));m.advance(10.)
        self.assertAlmostEqual(m.x,.03);self.assertEqual(m.v,0.)
        m.advance(100.);self.assertAlmostEqual(m.x,.03)
        feed(m,101.,30,30,(.1,0));feed(m,101.1)
        x=m.x;m.advance(101.2);self.assertAlmostEqual(m.x,x)
    def test_bad_data_clock_and_future_scan(self):
        m=StoppedMapping();feed(m,1)
        bad=diagnostic();bad[6]=float('nan');m.diagnostic(bad,1.1)
        self.assertFalse(m.admit(1.,1.05,1.2)[0])
        for i in range(11):feed(m,2+i*.1)
        self.assertEqual(m.admit(3.1,3.2,3.)[1],'future_scan')
        m.advance(1.);self.assertIsNone(m.safe);self.assertIsNone(m.still_since)
    def test_encoder_mode_needs_real_motion_stopped(self):
        m=StoppedMapping(use_encoders=True)
        for i in range(11):feed(m,i*.1)
        self.assertFalse(m.admit(.7,.8,1.)[0])
        for i in range(11):
            t=2+i*.1;feed(m,t);m.wheel_sample(.1,0,t)
        self.assertFalse(m.admit(2.7,2.8,3.)[0])
        for i in range(11):
            t=4+i*.1;feed(m,t);m.wheel_sample(0,0,t)
        self.assertTrue(m.admit(4.7,4.8,5.)[0])
    def test_config_has_stable_id(self):self.assertEqual(len(SETTINGS_ID),64)

if __name__=='__main__':unittest.main(verbosity=2)
