import json,sys,math,os
from pathlib import Path
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE/'support_navigation_gap12_20261019'))
os.environ['MIRS_SELF_FILTER_CONFIG']=str(HERE/'support_navigation_gap12_20261019/self_filter_config.json')
from live_scan_safety import LiveScan
data=json.loads((HERE/'post-gap12-deployed-verification-20261019.json').read_text(encoding='utf-8'))
for r in data['rows']:
 if 'ranges' not in r or r['navigation'][1]!='travel_direction_unobserved':continue
 live=LiveScan([math.nan if q is None else q for q in r['ranges']],r['amin'],r['increment'],.05,12.,r['laser'])
 print('STAMP',r['stamp'])
 for x in (.3,.4,.5):
  for i in range(7):
   y=live.geometry.front_half_width*(i/3-1)
   if live.observed(x,y,margin=0.) or live.bounded_gap(x,y):continue
   p=live.laser;a=math.atan2(y-p['y'],x-p['x'])-p['a']
   centre=live.amin+(len(live.ranges)-1)*live.inc/2
   a=centre+math.atan2(math.sin(a-centre),math.cos(a-centre));index=round((a-live.amin)/live.inc)
   boundary=[]
   for direction in (-1,1):
    for step in range(1,181):
     q=live.ranges[(index+direction*step)%len(live.ranges)]
     if math.isfinite(q):boundary.append((step,q));break
   print((round(x,3),round(y,3)),'boundaries',boundary,'span_deg',sum(q[0] for q in boundary)*abs(live.inc)*180/math.pi,'shadow',live.self_model.shadowed(x,y))
