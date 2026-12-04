import math,unittest
from unittest.mock import patch
import numpy as np
from pin_nav_core import Grid,follow,wrap,planning_bounds,avoidance_path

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
        source=info(20,20,.1);data=np.zeros(400,dtype=np.int8)
        grid=Grid(source,data,planning_bounds=planning_bounds((1.,1.),(26.,1.)))
        self.assertEqual(grid.plan((1.,1.),(26.,1.)),[[1.,1.],[26.,1.]])
        with self.assertRaisesRegex(ValueError,'25m'):
            grid.plan((1.,1.),(26.0001,1.))
    def test_local_unknown_padding_does_not_fabricate_observed_space(self):
        source=info(20,20,.1);source['origin']['position']={'x':.025,'y':-.075}
        values=np.zeros(400,dtype=np.int8);before=values.copy()
        start=(1.025,.925);goal=(11.025,.925)
        grid=Grid(source,values,planning_bounds=planning_bounds(start,goal))
        self.assertEqual(grid.plan(start,goal),[list(start),list(goal)])
        self.assertTrue(grid.observed_free(start))
        self.assertFalse(grid.observed_free(goal))
        self.assertFalse(grid.observed_free((1.975,.925)))
        self.assertAlmostEqual((grid.ox-.025)/.1,round((grid.ox-.025)/.1))
        self.assertAlmostEqual((grid.oy+.075)/.1,round((grid.oy+.075)/.1))
        np.testing.assert_array_equal(values,before)
        # Unknown padding is a route candidate only under the explicit policy.
        cautious=Grid(source,values,allow_unknown=False,planning_bounds=planning_bounds(start,goal))
        with self.assertRaises(ValueError):cautious.plan(start,goal)
    def test_padded_grid_preserves_occupied_and_live_obstacles(self):
        values=np.zeros((20,20),dtype=np.int8);values[10,15]=100
        bounds=planning_bounds((.6,1.),(10.,1.))
        grid=Grid(info(20,20,.1),values.ravel(),obstacles=[(5.,1.)],planning_bounds=bounds)
        self.assertFalse(grid.clear(grid.cell((1.55,1.05))))
        self.assertFalse(grid.clear(grid.cell((5.,1.))))
        self.assertFalse(grid.observed_free((1.55,1.05)))
        self.assertFalse(grid.observed_free((5.,1.)))
        self.assertFalse(grid.segment((.6,1.),(10.,1.)))
        self.assertFalse(grid.clear((0,0)))
        self.assertFalse(grid.clear((grid.w,grid.h//2)))
    def test_long_detour_is_not_rejected_by_old_twelve_metre_limit(self):
        values=np.zeros((100,300),dtype=np.int8);values[:40,120]=100
        grid=Grid(info(300,100,.1),values.ravel())
        path=grid.plan((2.,2.),(22.,2.))
        self.assertGreater(len(path),2)
        self.assertGreater(sum(math.dist(a,b) for a,b in zip(path,path[1:])),12.)
        self.assertTrue(all(grid.segment(a,b) for a,b in zip(path,path[1:])))
    def test_authorized_replan_can_temporarily_be_farther_than_twenty_five_metres(self):
        bounds=planning_bounds((1.,1.),(27.,1.))
        grid=Grid(info(20,20,.1),np.zeros(400,dtype=np.int8),planning_bounds=bounds)
        with self.assertRaisesRegex(ValueError,'25m'):grid.plan((1.,1.),(27.,1.))
        self.assertEqual(grid.plan((1.,1.),(27.,1.),max_distance=75.),[[1.,1.],[27.,1.]])
    def test_large_source_is_cropped_before_inflation_and_roi_is_bounded(self):
        data=np.zeros(2000000,dtype=np.int8)
        grid=Grid(info(2000,1000,.05),data,planning_bounds=planning_bounds((10.,10.)))
        self.assertLessEqual(grid.w*grid.h,15000)
        self.assertTrue(grid.observed_free((10.,10.)))
        with self.assertRaisesRegex(ValueError,'範囲が広すぎ'):
            Grid(info(20,20,.01),np.zeros(400,dtype=np.int8),planning_bounds=(-10.,-10.,10.,10.))
        with self.assertRaises(ValueError):Grid(info(2001,2000),[])
    def test_path_search_has_a_wall_clock_budget(self):
        values=np.zeros((100,100),dtype=np.int8);values[:,40]=100
        grid=Grid(info(),values.ravel())
        with patch('pin_nav_core.time.monotonic',side_effect=(100.,100.401)):
            with self.assertRaisesRegex(ValueError,'探索時間'):grid.plan((2.,3.),(6.,3.))
    def test_direct_route_respects_its_supplied_remaining_budget(self):
        grid=Grid(info(),np.zeros(10000,dtype=np.int8))
        with patch('pin_nav_core.time.monotonic',side_effect=(100.,100.011)):
            with self.assertRaisesRegex(ValueError,'探索時間'):
                grid.plan((2.,3.),(6.,3.),time_budget=.01)
    def test_avoidance_shares_one_budget_and_returns_a_previous_safe_candidate(self):
        now=[100.];budgets=[]
        class BoundedPlanner:
            def segment(self,a,b):return True
            def plan(self,start,goal,max_distance=None,time_budget=.4):
                budgets.append(time_budget)
                if len(budgets)==1:
                    now[0]+=.2
                    return [list(start),list(goal)]
                now[0]+=time_budget+.001
                raise ValueError('search deadline')
        with patch('pin_nav_core.time.monotonic',side_effect=lambda:now[0]):
            path=avoidance_path({'x':0.,'y':0.,'a':0.},[5.,0.],BoundedPlanner(),[])
        self.assertEqual(len(budgets),2)
        self.assertAlmostEqual(budgets[0],.4)
        self.assertAlmostEqual(budgets[1],.2)
        self.assertEqual(path[0],[0.,0.]);self.assertEqual(path[-1],[5.,0.])
    def test_avoidance_with_no_candidate_stops_when_its_total_budget_expires(self):
        now=[100.];budgets=[]
        class SlowPlanner:
            def segment(self,a,b):return True
            def plan(self,start,goal,max_distance=None,time_budget=.4):
                budgets.append(time_budget);now[0]+=time_budget+.001
                raise ValueError('search deadline')
        with patch('pin_nav_core.time.monotonic',side_effect=lambda:now[0]):
            with self.assertRaises(ValueError):
                avoidance_path({'x':0.,'y':0.,'a':0.},[5.,0.],SlowPlanner(),[])
        self.assertEqual(len(budgets),1)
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
