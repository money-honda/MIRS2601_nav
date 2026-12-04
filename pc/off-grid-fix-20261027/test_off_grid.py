import math,sys,unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parent/'candidate/tools'))
import navigation_policy as policy
from pin_nav_core import Grid,follow

def info(n):return {'width':n,'height':n,'resolution':.05,'origin':{'position':{'x':0.,'y':0.},'orientation':{'z':0.,'w':1.}}}

class OffGridTests(unittest.TestCase):
    def test_off_direct_at_edge_outside_occupied_unknown_and_tiny_map(self):
        for n in (1,4,40):
            for value in (-1,0,100):
                data=np.full(n*n,value,dtype=np.int8);original=data.copy()
                for start,goal in (((0.,0.),(.3,0.)),((-.1,-.1),(.2,-.1)),((n*.05,n*.05),(n*.05+.3,n*.05)),((.01,.01),(.31,.01))):
                    with self.subTest(n=n,value=value,start=start):
                        with patch.object(policy,'OBSTACLE_STOP_ENABLED',False):
                            grid=Grid(info(n),data,obstacles=[start,goal])
                            self.assertTrue(grid.ignore_obstacles)
                            self.assertEqual(grid.plan(start,goal),[list(start),list(goal)])
                            self.assertTrue(grid.segment(start,goal))
                            self.assertGreater(follow({'x':start[0],'y':start[1],'a':0.},[list(start),list(goal)],1,grid)[0],0.)
                        np.testing.assert_array_equal(data,original)
    def test_off_retains_input_distance_and_path_limits(self):
        grid=Grid(info(1),[100],ignore_obstacles=True)
        for start,goal in (((0.,0.),(math.nan,0.)),((0.,0.),(math.inf,0.)),((0.,0.),(1.01,0.))):
            with self.assertRaises(ValueError):grid.plan(start,goal)
        with patch.object(policy,'MAX_PATH_LENGTH',.2):
            with self.assertRaises(ValueError):grid.plan((0.,0.),(.3,0.))
        self.assertFalse(grid.segment((0.,0.),(math.nan,0.)))
    def test_on_retains_real_occupied_start_and_edge_errors(self):
        with patch.object(policy,'OBSTACLE_STOP_ENABLED',True):
            for n,start,data in ((40,(1.,1.),[100]*1600),(40,(.01,.01),[0]*1600),(1,(0.,0.),[0])):
                grid=Grid(info(n),data)
                self.assertFalse(grid.ignore_obstacles)
                with self.assertRaisesRegex(ValueError,'旋回に必要な空間'):
                    grid.plan(start,(start[0]+.3,start[1]))
    def test_explicit_grid_setting_stays_local_to_that_grid(self):
        with patch.object(policy,'OBSTACLE_STOP_ENABLED',False):
            strict=Grid(info(40),[100]*1600,ignore_obstacles=False)
            with self.assertRaises(ValueError):strict.plan((1.,1.),(1.3,1.))
        with patch.object(policy,'OBSTACLE_STOP_ENABLED',True):
            self.assertEqual(Grid(info(1),[100],ignore_obstacles=True).plan((0.,0.),(.3,0.)),[[0.,0.],[.3,0.]])

if __name__=='__main__':unittest.main(verbosity=2)
