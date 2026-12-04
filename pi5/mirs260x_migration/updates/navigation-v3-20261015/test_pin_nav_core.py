import math,unittest
import numpy as np
from pin_nav_core import Grid,follow,wrap

def info(w=100,h=100,r=.1):return {'width':w,'height':h,'resolution':r,'origin':{'position':{'x':0.,'y':0.},'orientation':{'z':0.,'w':1.}}}
class NavigationTests(unittest.TestCase):
    def test_path_around_wall(self):
        data=np.zeros((100,100),dtype=int);data[10:65,40]=100
        grid=Grid(info(),data.ravel());path=grid.plan((2,3),(6,3))
        self.assertTrue(all(grid.segment(a,b) for a,b in zip(path,path[1:])))
        self.assertTrue(any(p[1]>6.5 or p[1]<1. for p in path))
    def test_unknown_goal_and_footprint(self):
        data=np.zeros((100,100),dtype=int);data[:,40:]= -1
        grid=Grid(info(),data.ravel())
        for goal in [(5,3),(3.8,3)]:self.assertTrue(grid.plan((2,3),goal))
        with self.assertRaises(ValueError):grid.plan((2,3),(-1,3))
        with self.assertRaises(ValueError):Grid(info(),data.ravel(),allow_unknown=False).plan((2,3),(5,3))
    def test_live_obstacle_blocks_unknown(self):
        grid=Grid(info(),np.full(10000,-1),obstacles=[(4,3)])
        self.assertFalse(grid.segment((2,3),(6,3)))
        path=grid.plan((2,3),(6,3))
        self.assertTrue(all(grid.segment(a,b) for a,b in zip(path,path[1:])))
    def test_unknown_is_not_observed_free_evidence(self):
        values=np.zeros((100,100),dtype=int);values[30,30]=-1;values[50,50]=100
        grid=Grid(info(),values.ravel())
        self.assertTrue(grid.observed_free((2.,2.)))
        self.assertFalse(grid.observed_free((3.05,3.05)))
        self.assertFalse(grid.observed_free((5.05,5.05)))
    def test_disconnected(self):
        data=np.zeros((100,100),dtype=int);data[:,40]=100
        with self.assertRaises(ValueError):Grid(info(),data.ravel()).plan((2,3),(6,3))
    def test_coordinate_edges(self):
        grid=Grid(info(),np.zeros(10000));self.assertEqual(grid.cell((-.01,0)),(-1,0))
        self.assertFalse(grid.clear((0,0)));self.assertFalse(grid.clear((100,50)))
    def test_distance_limit(self):
        with self.assertRaises(ValueError):Grid(info(),np.zeros(10000)).plan((1,1),(8,8))
    def test_heading_and_arrival(self):
        grid=Grid(info(),np.zeros(10000));path=[[2,2],[2,3]]
        v,w,i,done=follow({'x':2,'y':2,'a':math.pi/2},path,1,grid)
        self.assertAlmostEqual(v,.1);self.assertAlmostEqual(w,0)
        v,w,i,done=follow({'x':2,'y':2,'a':0},path,1,grid)
        self.assertEqual(v,0);self.assertGreater(w,0)
        self.assertTrue(follow({'x':2,'y':2.91,'a':0},path,1,grid)[-1])
    def test_obstacle_change(self):
        data=np.zeros((100,100),dtype=int);data[30,20]=100
        with self.assertRaises(ValueError):follow({'x':2,'y':2,'a':math.pi/2},[[2,2],[2,4]],1,Grid(info(),data.ravel()))
    def test_near_corner_does_not_skip_into_obstacle(self):
        class Corner:
            def segment(self,a,b):return b!=[1.0,0.0]
        path=[[0.,0.],[.1,.1],[1.,0.]]
        _,_,index,_=follow({'x':0.,'y':0.,'a':0.},path,1,Corner())
        self.assertEqual(index,1)
    def test_corner_cut(self):
        data=np.ones((10,10),dtype=int)*100;data[4,4]=0;data[5,5]=0
        with self.assertRaises(ValueError):Grid(info(10,10),data.ravel(),radius=0).plan((.45,.45),(.55,.55))

if __name__=='__main__':unittest.main()
