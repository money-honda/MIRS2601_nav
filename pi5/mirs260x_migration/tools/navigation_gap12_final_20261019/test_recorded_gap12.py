"""Replay the exact failing scans with their independently recorded map checks."""
import importlib.util,json,math,os,unittest
from pathlib import Path
from unittest.mock import patch
from live_scan_safety import LiveScan

HERE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('baseline_safety',HERE/'baseline_live_scan_safety.py')
baseline=importlib.util.module_from_spec(spec);spec.loader.exec_module(baseline)

class RecordedGapTests(unittest.TestCase):
    def test_recorded_20_degree_boundary_and_real_hit_outside_mask(self):
        data=json.loads((HERE/'fixtures/post-gap12-deployed-verification.json').read_text(encoding='utf-8'))
        missing=obstacles=0
        with patch.dict(os.environ,{'MIRS_SELF_FILTER_CONFIG':str(HERE/'self_filter_config.json')}):
            for row in data['rows']:
                if 'ranges' not in row:continue
                values=[math.nan if q is None else q for q in row['ranges']]
                live=LiveScan(values,row['amin'],row['increment'],.05,12.,row['laser'])
                if row['navigation'][1]=='travel_direction_unobserved':
                    missing+=1
                    self.assertTrue(live.bounded_gap(.3,.18666666666666668))
                    self.assertTrue(live.allows(.1,0.,lambda x,y:True)[0])
                    self.assertFalse(live.allows(.1,0.,lambda x,y:False)[0])
                else:
                    obstacles+=1
                    self.assertEqual(live.allows(.1,0.,lambda x,y:True),(False,'front_obstacle'))
        self.assertEqual((missing,obstacles),(3,1))

    def test_exact_stationary_failures_with_real_map_support(self):
        data=json.loads((HERE/'fixtures/post-gap12-recorded-comparison.json').read_text(encoding='utf-8'))
        rows=[r for r in data['observations'] if 'ranges' in r]
        self.assertEqual(len(rows),14)
        self.assertEqual(data['raw_cmd_publishers'],0)
        with patch.dict(os.environ,{'MIRS_SELF_FILTER_CONFIG':str(HERE/'self_filter_config.json')}):
            for row in rows:
                values=[math.nan if q is None else q for q in row['ranges']]
                args=(values,row['amin'],row['increment'],row['minimum'],row['maximum'],row['laser'])
                support={(round(x,8),round(y,8)):v for x,y,v in row['support']}
                def known_free(x,y):
                    key=(round(x,8),round(y,8))
                    self.assertIn(key,support,'Map evidence must have actually been recorded')
                    return support[key]
                old=baseline.LiveScan(*args);new=LiveScan(*args)
                self.assertEqual(list(old.allows(.1,0.,known_free)),row['before'])
                self.assertEqual(list(new.allows(.1,0.,known_free)),row['after'])
                self.assertFalse(new.allows(.1,0.,lambda x,y:False)[0])

if __name__=='__main__':unittest.main()
