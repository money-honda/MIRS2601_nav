"""Reproduce the observed stop on the same paired scans, without motion."""
import json
import math
from pathlib import Path
import unittest
import zipfile

from front_obstacle_logic import scan_points
from live_scan_safety import LiveScan
from self_filter_model import load_model

HERE=Path(__file__).resolve().parent


class RecordedPostAlignmentTests(unittest.TestCase):
    def test_recorded_right_post_edge_is_removed_and_other_hits_are_preserved(self):
        path=next(p for p in (HERE.parent/'post-scan-diagnostic-20261019.zip',
                             HERE.parents[1]/'logs/post-scan-diagnostic-20261019.zip') if p.exists())
        data=json.loads(zipfile.ZipFile(path).read('scans.json'))
        model=load_model(HERE/'self_filter_config.json');pose=dict(zip(('x','y','a'),model.laser))
        old_blocked=new_blocked=0
        self.assertEqual(len(data['paired_scans']),51)
        for pair in data['paired_scans']:
            s=pair['raw'];raw=[math.nan if q is None else q for q in s['ranges']]
            previous=[math.nan if q is None else q for q in pair['filtered']['ranges']]
            filtered,indices,_=model.filter(raw,s['angle_min'],s['angle_increment'],s['range_min'],s['range_max'])
            args=(s['angle_min'],s['angle_increment'],s['range_min'],s['range_max'],pose)
            old=LiveScan(previous,*args);new=LiveScan(filtered,*args)
            old_blocked+=not old.allows(.1,0.,known_free=lambda x,y:True)[0]
            new_blocked+=not new.allows(.1,0.,known_free=lambda x,y:True)[0]
            self.assertLess(len(indices),len(raw)*.05)
            for i,(before,after) in enumerate(zip(raw,filtered)):
                if i not in indices:
                    self.assertTrue((math.isnan(before) and math.isnan(after)) or before==after)
                else:
                    angle=pose['a']+s['angle_min']+i*s['angle_increment']
                    x=pose['x']+before*math.cos(angle);y=pose['y']+before*math.sin(angle)
                    self.assertTrue(any(p.contains(x,y,model.margin) for p in model.posts))
        self.assertEqual(old_blocked,14)
        self.assertEqual(new_blocked,0)


if __name__=='__main__':unittest.main()
