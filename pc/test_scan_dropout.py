import json,math,unittest
from pathlib import Path
from live_scan_safety import LiveScan


class DropoutTests(unittest.TestCase):
    def replay(self):
        data=json.loads(Path(__file__).with_name('test_scan_dropout_fixture.json').read_text())
        data['ranges']=[float('nan') if v is None else v for v in data['ranges']]
        return LiveScan(data['ranges'],data['angle_min'],data['increment'],data['range_min'],data['range_max'],data['laser_in_body'])

    def scan(self,half_gap=0):
        values=[4.]*1080
        for i in range(540-half_gap,541+half_gap):values[i]=float('nan')
        return LiveScan(values,-math.pi,2*math.pi/1080,.05,40,{'x':0,'y':0,'a':0})

    def test_recorded_stationary_scene_allows_motion(self):
        scan=self.replay();self.assertTrue(scan.healthy)
        for v,w in ((.1,0),(0,.2),(0,-.2)):
            self.assertTrue(scan.allows(v,w,known_free=lambda x,y:True)[0],(v,w,scan.allows(v,w)))

    def test_real_returns_still_block_motion(self):
        scan=self.replay();scan.points.append((.49,0))
        self.assertFalse(scan.allows(.1,0)[0]);self.assertTrue(scan.allows(0,.2)[0])
        scan.points.append((0,.29))
        self.assertFalse(scan.allows(0,.2)[0])

    def test_both_boundaries_and_bounded_span_required(self):
        self.assertTrue(self.scan(14).observed(.3,0))
        self.assertFalse(self.scan(14).observed(.8,0),'Large physical gap was accepted')
        self.assertFalse(self.scan(30).observed(.3,0),'Broad blind wedge was accepted')
        scan=self.scan(14);scan.ranges[525]=.2
        self.assertFalse(scan.observed(.3,0),'Near return was ignored at the gap boundary')

    def test_no_one_sided_extrapolation(self):
        scan=LiveScan([float('nan')]*20+[4.]*160,-math.pi/2,math.pi/180,.05,40,{'x':0,'y':0,'a':0})
        self.assertFalse(scan.observed(0,-.3))

    def test_only_confirmed_map_can_support_a_laser_hole(self):
        scan=self.scan(30)
        self.assertFalse(scan.allows(.1,0)[0])
        self.assertFalse(scan.allows(.1,0,known_free=lambda x,y:True)[0],'Broad blind wedge must not authorize 50cm travel clearance')
        scan=self.scan(14)
        self.assertTrue(scan.allows(.1,0,known_free=lambda x,y:True)[0])
        self.assertFalse(scan.allows(.1,0,known_free=lambda x,y:False)[0])
        scan.points.append((.45,0))
        self.assertFalse(scan.allows(.1,0,known_free=lambda x,y:True)[0],'Map overrode a live obstacle')
        scan=LiveScan([float('nan')]*1080,-math.pi,math.pi/540,.05,40,{'x':0,'y':0,'a':0})
        self.assertFalse(scan.allows(.1,0,known_free=lambda x,y:True)[0],'Map overrode invalid scan')


if __name__=='__main__':unittest.main()
