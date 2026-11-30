import sys, tempfile
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
from virtual_walls import WallStore, rasterize
from pin_nav_core import Grid

info={'width':100,'height':100,'resolution':.1,
      'origin':{'position':{'x':-5.,'y':-5.},'orientation':{'x':0.,'y':0.,'z':0.,'w':1.}},
      'map_load_time':{'sec':10,'nanosec':2}}
with tempfile.TemporaryDirectory() as d:
    store=WallStore(Path(d)/'walls.json')
    assert store.get(info)['walls']==[]
    first=store.replace(info,[[[0,-2],[0,2]]])
    assert store.get(info)==first
    other=dict(info,map_load_time={'sec':11,'nanosec':2})
    assert store.get(other)['walls']==[]
    assert store.replace(other,[])['revision']!=first['revision']

# Obstacles are ignored here by design, but a hand-drawn wall stays mandatory.
grid=Grid(info,[0]*10000,radius=.1,allow_unknown=True,ignore_obstacles=True,
            planning_bounds=(-2,-2,2,2),forbidden_walls=[[[0,-1.5],[0,1.5]]])
path=grid.plan((-1,0),(1,0),max_distance=3,time_budget=1)
assert len(path)>2, path
assert all(grid.segment(a,b) for a,b in zip(path,path[1:])), path
clear=Grid(info,[0]*10000,radius=.1,ignore_obstacles=True,planning_bounds=(-2,-2,2,2))
assert clear.plan((-1,0),(1,0),max_distance=3)==[[-1,0],[1,0]]
print('virtual wall store and planner checks passed')
