import json, math
from pathlib import Path
import numpy as np
root=Path(__file__).parent
state=json.loads((root/'live-map-state.json').read_text())
m=json.loads((root/'map-resume-20261013-y-forward/after_motor_forward_2m.json').read_text())
info=m['info']; origin=info['origin']['position']; r=info['resolution']
grid=np.asarray(m['data']).reshape(info['height'],info['width'])
y,x=np.where(grid>=50)
walls=np.column_stack((origin['x']+(x+.5)*r,origin['y']+(y+.5)*r))
scan=state['scan']; robot=state['scan_in_map']['robot_pose']
samples=[(d,scan['angle_min']+i*scan['angle_increment']) for i,d in enumerate(scan['ranges']) if i%8==0 and d is not None and scan['range_min']<=d<=min(scan['range_max'],8)]
d=np.array([x[0] for x in samples]); a=np.array([x[1] for x in samples])
def score(offset):
    heading=robot['a']+math.radians(offset)
    lx=robot['x']+.005*math.cos(heading)+.005*math.sin(heading)
    ly=robot['y']+.005*math.sin(heading)-.005*math.cos(heading)
    angles=a+heading+math.pi
    pts=np.column_stack((lx+d*np.cos(angles),ly+d*np.sin(angles)))
    near=np.sqrt(((pts[:,None,:]-walls[None,:,:])**2).sum(axis=2).min(axis=1))
    return {'offset_deg':float(offset),'capped_mean_squared_distance':float(np.mean(np.minimum(near,.3)**2)), 'median_m':float(np.median(near)), 'within_15cm':float(np.mean(near<=.15))}
results=[score(k) for k in range(-30,31)]
results.sort(key=lambda x:x['capped_mean_squared_distance'])
report={'current':score(0),'best_local_angle_candidates':results[:5],'robot_pose':robot,'samples':len(samples),'warning':'Read-only fixed-position angle comparison; not an authoritative localization estimate.'}
(root/'rotation-alignment-diagnostic-20261013.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report))
