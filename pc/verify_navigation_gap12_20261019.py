"""Passive verification of deployed navigation and independent guard checks."""
import json,math,sys,time,hashlib
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import numpy as np
import rclpy
from pin_navigation import PinNavigation
from robot_geometry import GEOMETRY
rclpy.init(args=['--ros-args','-r','__node:=deployed_post_gap_readonly'])
n=PinNavigation();rows=[];errors={};last=None;until=time.monotonic()+25
try:
 while time.monotonic()<until and len(rows)<40:
  rclpy.spin_once(n,timeout_sec=.025)
  try:
   pose=n.ready()
   if n.live_stamp==last:continue
   last=n.live_stamp
   p=n.live_pose;c,s=math.cos(p['a']),math.sin(p['a']);m=n.map.info
   cells=np.asarray(n.map.data).reshape((m.height,m.width))
   radius=max(1,math.ceil(GEOMETRY.turn_radius/m.resolution))
   def guard_free(x,y):
    ix=math.floor((p['x']+c*x-s*y-m.origin.position.x)/m.resolution)
    iy=math.floor((p['y']+s*x+c*y-m.origin.position.y)/m.resolution)
    return bool(ix>=radius and iy>=radius and ix+radius<m.width and iy+radius<m.height and
      np.all(cells[iy-radius:iy+radius+1,ix-radius:ix+radius+1]==0))
   nav=n.motion_allowed(.1,0.,pose)
   guard=n.live.allows(.1,0.,known_free=guard_free)
   row={'stamp':last,'navigation':nav,'guard':guard}
   if not nav[0] or not guard[0]:
    row['near_points']=[q for q in n.live.points if math.hypot(*q)<.7]
    row['ranges']=[q if math.isfinite(q) else None for q in n.live.ranges]
    row['amin']=n.live.amin;row['increment']=n.live.inc;row['laser']=n.live.laser
   rows.append(row)
  except Exception as e:errors[str(e)]=errors.get(str(e),0)+1
 result={'samples':len(rows),'navigation_allowed':sum(r['navigation'][0] for r in rows),
  'guard_allowed':sum(r['guard'][0] for r in rows),'startup_or_freshness_waits':errors,
  'raw_cmd_publishers':n.count_publishers('/cmd_vel'),'rows':rows,
  'code_sha256':hashlib.sha256((ROOT/'tools/live_scan_safety.py').read_bytes()).hexdigest(),
  'config_sha256':hashlib.sha256((ROOT/'tools/self_filter_config.json').read_bytes()).hexdigest()}
 (ROOT/'logs/post-gap12-final-verification-20261019.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
 print(json.dumps({k:v for k,v in result.items() if k!='rows'},ensure_ascii=False))
finally:n.destroy_node();rclpy.shutdown()
