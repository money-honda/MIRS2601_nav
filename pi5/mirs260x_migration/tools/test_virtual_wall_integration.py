"""No ROS publishers or physical motion; run: python3 tools/test_virtual_wall_integration.py."""
import tempfile
import unittest
from pathlib import Path
from virtual_walls import WallStore, validate
from pin_nav_core import Grid

class VirtualWallTests(unittest.TestCase):
    def setUp(self):
        self.info={'map_load_time':{'sec':1,'nanosec':2},'width':80,'height':80,'resolution':.1,
                   'origin':{'position':{'x':0,'y':0},'orientation':{'w':1,'z':0}}}
        self.walls=[[[4,2],[4,6]]]

    def test_persistent_session_and_revision(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'walls.json'
            original=WallStore(path).get(self.info)
            written=WallStore(path).replace(self.info,self.walls)
            self.assertNotEqual(original['revision'],written['revision'])
            self.assertEqual(WallStore(path).get(self.info),written)
            new_info={**self.info,'map_load_time':{'sec':3,'nanosec':0}}
            self.assertEqual(WallStore(path).get(new_info)['walls'],[])
            self.assertEqual(WallStore(path).get(self.info),written)

    def test_wall_blocks_even_with_sensor_stop_off(self):
        start,goal=(2.,4.),(6.,4.)
        plain=Grid(self.info,[0]*6400,radius=.2,ignore_obstacles=True)
        wall=Grid(self.info,[0]*6400,radius=.2,ignore_obstacles=True,forbidden_walls=self.walls)
        self.assertTrue(plain.segment(start,goal))
        self.assertFalse(wall.segment(start,goal))
        path=wall.plan(start,goal,max_distance=10,max_path_length=20,time_budget=2)
        self.assertGreater(len(path),2)
        self.assertTrue(all(wall.segment(a,b) for a,b in zip(path,path[1:])))

    def test_invalid_coordinates(self):
        for walls in [[[[0,0],[0,0]]],[[[0,0],[float('nan'),2]]],[[[True,0],[1,2]]]]:
            with self.subTest(walls=walls),self.assertRaises(ValueError):validate(walls)

if __name__=='__main__':unittest.main()
