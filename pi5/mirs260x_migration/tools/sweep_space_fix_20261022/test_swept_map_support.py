import importlib.util,json,math,os,unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np
from pin_nav_core import Grid
from live_scan_safety import LiveScan

HERE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('baseline_grid',HERE/'baseline_pin_nav_core.py')
baseline=importlib.util.module_from_spec(spec);spec.loader.exec_module(baseline)

class SweptMapSupportTests(unittest.TestCase):
 def info(self):
  return {'width':100,'height':100,'resolution':.05,
   'origin':{'position':{'x':-2.5,'y':-2.5},'orientation':{'z':0.,'w':1.}}}
 def test_point_evidence_is_not_a_second_inflated_robot_centre(self):
  values=np.zeros((100,100),dtype=int);values[:,63]=100
  grid=Grid(self.info(),values.flatten().tolist());point=(.32,0.)
  self.assertFalse(grid.clear(grid.cell(point)))
  self.assertTrue(grid.observed_free(point))
  self.assertFalse(grid.segment((0.,0.),point))
  with self.assertRaises(ValueError):grid.plan((0.,0.),point)
 def test_every_unknown_or_occupied_patch_cell_still_rejects_map_support(self):
  for value in (-1,1,49,50,100):
   for dy in (-1,0,1):
    for dx in (-1,0,1):
     values=np.zeros((100,100),dtype=int);values[50+dy,50+dx]=value
     self.assertFalse(Grid(self.info(),values.flatten().tolist()).observed_free((0.,0.)))
 def test_map_edges_and_outside_map_cannot_prove_free_space(self):
  grid=Grid(self.info(),[0]*10000)
  for point in ((-2.49,0),(2.49,0),(0,-2.49),(0,2.49),(10,10)):
   self.assertFalse(grid.observed_free(point))
 def test_live_hit_overrides_an_older_free_map_patch(self):
  grid=Grid(self.info(),[0]*10000,obstacles=[(.04,.04)])
  self.assertTrue(grid.known_free[50,50])
  self.assertFalse(grid.observed_free((0.,0.)))
 def test_recorded_turn_and_ramp_keep_live_obstacle_and_map_checks(self):
  data=json.loads((HERE/'fixtures/scan-sweep-diagnostic.json').read_text(encoding='utf-8'))
  row=data['rows'][0];s=row['scan'];pose=row['pose'];m=row['map']
  self.assertEqual(data['raw_cmd_publishers'],0)
  with patch.dict(os.environ,{'MIRS_SELF_FILTER_CONFIG':str(HERE/'self_filter_config.json')}):
   args=([math.nan if q is None else q for q in s['ranges']],s['amin'],s['increment'],s['minimum'],s['maximum'],s['laser'])
   live=LiveScan(*args);old=baseline.Grid(m['info'],m['data'],obstacles=live.world_points(pose))
   grid=Grid(m['info'],m['data'],obstacles=live.world_points(pose))
   c,t=math.cos(pose['a']),math.sin(pose['a'])
   def known(model,x,y):return model.observed_free((pose['x']+c*x-t*y,pose['y']+t*x+c*y))
   for check in row['checks']:
    v,w=check['v'],check['w']
    self.assertEqual(list(live.allows(v,w,lambda x,y:known(old,x,y))),check['result'])
    self.assertTrue(live.allows(v,w,lambda x,y:known(grid,x,y))[0])
   self.assertFalse(live.allows(0.,-.2,lambda x,y:False)[0])
   live.points.append((.29,-.20))
   self.assertFalse(live.allows(0.,-.2,lambda x,y:known(grid,x,y))[0])

if __name__=='__main__':unittest.main()
