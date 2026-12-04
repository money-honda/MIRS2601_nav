import time,json,urllib.request
from pathlib import Path
p=Path('logs/camera-identity-reentry-20261019.json');start=time.monotonic();waiting_start=None
r=dict(selected_id='P01',samples=0,visible_samples=0,waiting_samples=0,max_waiting_seconds=0.,returned_same_id=False,selected_id_changed=False,images_saved=False,biometrics_saved=False,motion_enabled=False)
while time.monotonic()-start<300:
 try:
  s=json.load(urllib.request.urlopen('http://127.0.0.1:8770/status',timeout=2));a=s['identity'];now=time.monotonic();r['samples']+=1
  if a['selected_id']!='P01':r['selected_id_changed']=True
  if a['state']=='visible' and a['selected_id']=='P01':
   r['visible_samples']+=1
   if r['max_waiting_seconds']>=5:r['returned_same_id']=True
   waiting_start=None
  else:
   r['waiting_samples']+=1
   if waiting_start is None:waiting_start=now
   r['max_waiting_seconds']=round(max(r['max_waiting_seconds'],now-waiting_start),2)
  r['last_state']=a['state'];r['elapsed_seconds']=round(now-start,2);r['registered_count']=a['registered_count'];r['memory_peak_mb']=s['memory_peak_mb']
  temp=p.with_suffix('.tmp');temp.write_text(json.dumps(r,indent=2));temp.replace(p)
 except (OSError,ValueError):pass
 time.sleep(.5)
