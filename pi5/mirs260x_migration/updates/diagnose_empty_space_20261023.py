"""Read-only reproduction of curved-motion scan and map validation."""
from pathlib import Path
import sys,time,json,math
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
import rclpy
from pin_navigation import PinNavigation
from rosidl_runtime_py.convert import message_to_ordereddict
rclpy.init(args=['--ros-args','-r','__node:=empty_space_diagnostic_readonly'])
n=PinNavigation();rows=[];waits={};last=None;end=time.monotonic()+30
def missing_samples(v,w,pose):
 live=n.live;g=live.geometry;extent=max(g.width,g.length)/2+g.margin
 steps=math.ceil(2*extent/.06);c,s=math.cos(pose['a']),math.sin(pose['a']);bad=[]
 for dt in (.25,.5,.8):
  a=w*dt;ca,sa=math.cos(a),math.sin(a)
  px,py=(v*dt,0.) if abs(w)<1e-6 else (v/w*sa,v/w*(1-ca))
  for i in range(steps+1):
   for j in range(steps+1):
    x,y=-extent+2*extent*i/steps,-extent+2*extent*j/steps
    if not g.inside_body(x,y,g.margin):continue
    bx,by=px+ca*x-sa*y,py+sa*x+ca*y
    if g.inside_body(bx,by,g.margin) or live.observed(bx,by):continue
    world=(pose['x']+c*bx-s*by,pose['y']+s*bx+c*by);ix,iy=n.grid.cell(world)
    support=n.grid.observed_free(world);shadow=bool(live.self_model and live.self_model.shadowed(bx,by))
    gap=live.bounded_gap(bx,by)
    if support and (not shadow or gap):continue
    bad.append({'body':[bx,by],'world':world,'dt':dt,'map_support':support,'shadow':shadow,'bounded_gap':gap,
      'observed_zero_margin':live.observed(bx,by,margin=0.),'inflated_clear':n.grid.clear((ix,iy)),
      'known_patch':n.grid.known_free[max(0,iy-1):iy+2,max(0,ix-1):ix+2].tolist()})
    if len(bad)>=5:return bad
 return bad
try:
 while time.monotonic()<end and len(rows)<30:
  rclpy.spin_once(n,timeout_sec=.025)
  try:
   pose=n.ready()
   if n.live_stamp==last:continue
   last=n.live_stamp;checks=[]
   for v,w in ((.1,0),(.1,-.1),(.1,.1),(0,-.2),(0,.2),(.02,-.1),(.1,-.3),(.1,.3),(.3,0),(.3,-.03),(.3,.03),(-.1,0)):
    result=n.motion_allowed(v,w,pose)
    checks.append({'v':v,'w':w,'result':result,'missing':missing_samples(v,w,pose) if not result[0] else []})
   row={'stamp':last,'pose':pose,'checks':checks,'near_points':[p for p in n.live.points if math.hypot(*p)<.7]}
   if not rows:
    row['scan']={'ranges':[q if math.isfinite(q) else None for q in n.live.ranges],
     'amin':n.live.amin,'increment':n.live.inc,'minimum':n.live.minimum,'maximum':n.live.maximum,'laser':n.live.laser}
    row['map']={'info':message_to_ordereddict(n.map.info),'data':list(n.map.data)}
   rows.append(row)
  except Exception as e:waits[str(e)]=waits.get(str(e),0)+1
 result={'rows':rows,'waits':waits,'raw_cmd_publishers':n.count_publishers('/cmd_vel')}
 (ROOT/'logs/empty-space-passive-20261023.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
 print(json.dumps({'samples':len(rows),'waits':waits,'raw_cmd_publishers':result['raw_cmd_publishers'],
  'allowed_by_case':[{'v':c['v'],'w':c['w'],'allowed':sum(r['checks'][i]['result'][0] for r in rows)} for i,c in enumerate(rows[0]['checks'])] if rows else None},ensure_ascii=False))
finally:n.destroy_node();rclpy.shutdown()
