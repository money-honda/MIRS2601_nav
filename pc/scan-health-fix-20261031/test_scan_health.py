"""Regression tests using actual failing scan pairs and independent faults."""
import copy
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace as S
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'candidate/tools'))
from front_obstacle_logic import scan_healthy,scan_points,front_clear,StopGate
from live_scan_safety import LiveScan
from scan_pairing import RawScanCache,RawScanPending,RawScanMismatch
from self_filter_model import active_model

MODEL=active_model()
POSE=dict(zip(('x','y','a'),MODEL.laser))
EXAMPLES=json.loads((ROOT/'candidate/evidence/paired-examples.json').read_text(encoding='utf-8'))

def args(example,ranges):
    return (ranges,example['angle_min'],example['increment'],example['range_min'],example['range_max'],POSE)

def message(sec=1,nanosec=2):
    e=EXAMPLES[0]
    return S(header=S(stamp=S(sec=sec,nanosec=nanosec),frame_id=MODEL.frame_id),
             ranges=list(e['raw_ranges']),angle_min=e['angle_min'],angle_max=math.pi,
             angle_increment=e['increment'],time_increment=.0001,scan_time=.1,
             range_min=e['range_min'],range_max=e['range_max'])

class ScanHealthTests(unittest.TestCase):
    def test_all_recorded_false_failures_recover_without_changing_points(self):
        for e in EXAMPLES:
            with self.subTest(stamp=e['row']['stamp']):
                raw,filtered=e['raw_ranges'],e['filtered_ranges']
                self.assertTrue(scan_healthy(*args(e,raw)))
                self.assertFalse(scan_healthy(*args(e,filtered)))
                live=LiveScan(*args(e,filtered),source_ranges=raw)
                self.assertTrue(live.healthy)
                self.assertFalse(live.filtered_healthy)
                self.assertEqual(live.health_source,'verified_raw')
                self.assertIs(live.ranges,filtered)
                self.assertEqual(live.points,scan_points(*args(e,filtered)))
                self.assertEqual(live.masked_return_count,sum(e['row']['masks'].values()))

    def test_default_remains_strict(self):
        e=EXAMPLES[0]
        self.assertFalse(LiveScan(*args(e,e['filtered_ranges'])).healthy)
        self.assertEqual(front_clear(*args(e,e['filtered_ranges']))[1],'insufficient_scan')

    def test_true_missing_wedge_and_no_data_remain_unhealthy(self):
        e=EXAMPLES[0]
        for raw in ([math.nan]*1080,[math.inf]*1080,
                    [math.nan if i<200 else 2. for i in range(1080)]):
            filtered,_,_=MODEL.filter(raw,e['angle_min'],e['increment'],e['range_min'],e['range_max'])
            live=LiveScan(*args(e,filtered),source_ranges=raw)
            self.assertFalse(live.healthy)
            self.assertFalse(front_clear(*args(e,filtered),health_ranges=live.health_ranges)[0])

    def test_unexpected_mask_or_distance_mutation_is_rejected(self):
        e=EXAMPLES[0]
        i=next(i for i,v in enumerate(e['filtered_ranges']) if math.isfinite(v) and v>1.)
        for value in (math.nan,math.inf,.4,3.14159):
            changed=list(e['filtered_ranges']);changed[i]=value
            with self.assertRaises(ValueError):LiveScan(*args(e,changed),source_ranges=e['raw_ranges'])
        with self.assertRaises(ValueError):
            LiveScan(*args(e,e['filtered_ranges']),source_ranges=e['raw_ranges'][:-1])

    def test_model_or_transform_mismatch_is_rejected(self):
        e=EXAMPLES[0];a=list(args(e,e['filtered_ranges']));a[-1]={**POSE,'x':POSE['x']+.02}
        with self.assertRaises(ValueError):LiveScan(*a,source_ranges=e['raw_ranges'])
        with patch('live_scan_safety.active_model',return_value=None):
            with self.assertRaises(ValueError):LiveScan(*args(e,e['filtered_ranges']),source_ranges=e['raw_ranges'])

    def test_removed_returns_and_post_shadows_are_not_observed(self):
        e=EXAMPLES[0];live=LiveScan(*args(e,e['filtered_ranges']),source_ranges=e['raw_ranges'])
        tested=0
        for i,(r,f) in enumerate(zip(e['raw_ranges'],e['filtered_ranges'])):
            if math.isfinite(r) and math.isnan(f):
                a=POSE['a']+e['angle_min']+i*e['increment']
                x=POSE['x']+(r+.20)*math.cos(a);y=POSE['y']+(r+.20)*math.sin(a)
                if MODEL.shadowed(x,y):
                    self.assertFalse(live.observed(x,y));tested+=1
        self.assertGreater(tested,40)

    def test_near_obstacle_outside_masks_still_stops(self):
        e=EXAMPLES[0];raw=[2.]*1080
        # Body front: laser faces backwards, so scan minimum points forward.
        raw[0]=.4
        filtered,_,_=MODEL.filter(raw,e['angle_min'],e['increment'],e['range_min'],e['range_max'])
        self.assertEqual(filtered[0],.4)
        live=LiveScan(*args(e,filtered),source_ranges=raw)
        self.assertTrue(live.healthy)
        clear,reason,_=front_clear(*args(e,filtered),health_ranges=live.health_ranges)
        self.assertFalse(clear);self.assertEqual(reason,'front_obstacle')
        self.assertFalse(live.allows(.05,0)[0])

    def test_pairing_requires_exact_stamp_and_metadata(self):
        cache=RawScanCache();raw=message();cache.add(raw)
        self.assertIs(cache.ranges_for(copy.deepcopy(raw)),raw.ranges)
        for field in ('frame_id','stamp'):
            other=copy.deepcopy(raw)
            if field=='frame_id':other.header.frame_id='wrong'
            else:other.header.stamp.nanosec+=1
            with self.assertRaises(RawScanMismatch if field=='frame_id' else RawScanPending):cache.ranges_for(other)
        for field in ('angle_min','angle_max','angle_increment','time_increment','scan_time','range_min','range_max'):
            other=copy.deepcopy(raw);setattr(other,field,getattr(other,field)+.001)
            with self.subTest(field=field),self.assertRaises(RawScanMismatch):cache.ranges_for(other)
        other=copy.deepcopy(raw);other.ranges.pop()
        with self.assertRaises(RawScanMismatch):cache.ranges_for(other)

    def test_bounded_cache_preserves_out_of_order_frames_without_substitution(self):
        cache=RawScanCache(limit=2);first,second,third=message(1),message(2),message(3)
        cache.add(second);cache.add(first)
        self.assertIs(cache.ranges_for(second),second.ranges)
        cache.add(third);self.assertEqual(len(cache.frames),2)
        with self.assertRaises(RawScanPending):cache.ranges_for(second)
        self.assertIs(cache.ranges_for(first),first.ranges)
        invalid=message();invalid.ranges=[];self.assertFalse(cache.add(invalid))
        for limit in (0,129,True,2.5):
            with self.assertRaises(ValueError):RawScanCache(limit)

    def test_sensor_fault_latches_and_reset_requires_fresh_stopped_state(self):
        gate=StopGate()
        self.assertEqual(gate.decide(True,True,True,True,True,scan_valid=False),(False,'latched_stop'))
        self.assertFalse(gate.reset(True,False,True,True))
        self.assertFalse(gate.reset(True,True,False,True))
        self.assertFalse(gate.reset(True,True,True,False))
        self.assertEqual(gate.decide(True,True,True,True,True),(False,'latched_stop'))
        self.assertTrue(gate.reset(True,True,True,True))

if __name__=='__main__':unittest.main(verbosity=2)
