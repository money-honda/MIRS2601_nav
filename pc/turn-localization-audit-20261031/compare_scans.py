"""Offline body-frame scan fit. No ROS, calibration writes or motion commands."""
import json,math
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parent
trial=json.loads((ROOT.parent/'turn-output-calibration-20261031/verification/external-angle-first-trial.json').read_text(encoding='utf-8'))
rows=trial['nav_events'];before=next(r for r in rows if r['navigation']['state']=='turn_coarse');after=rows[-1]
def points(row):
    scan=row['scan'];ranges=np.array([math.nan if r is None else r for r in scan['ranges']],dtype=float)
    index=np.arange(len(ranges));valid=np.isfinite(ranges)&(ranges>=.65)&(ranges<=8.)
    index=index[valid][::3];r=ranges[index];p=scan['laser_in_body'];a=p['a']+scan['angle_min']+index*scan['increment']
    return np.column_stack((p['x']+r*np.cos(a),p['y']+r*np.sin(a)))
A=points(before);B=points(after)
def fit(degrees):
    a=math.radians(degrees);rotation=np.array([[math.cos(a),-math.sin(a)],[math.sin(a),math.cos(a)]])
    rotated=B@rotation.T;translation=np.zeros(2)
    for _ in range(7):
        shifted=rotated+translation
        d=((shifted[:,None,:]-A[None,:,:])**2).sum(axis=2);j=d.argmin(axis=1);res=np.sqrt(d[np.arange(len(B)),j])
        chosen=np.argsort(res)[:int(len(B)*.70)]
        delta=np.median(A[j[chosen]]-shifted[chosen],axis=0);translation+=delta
        size=np.linalg.norm(translation)
        if size>.15:translation*=.15/size
    d=np.sqrt(((rotated[:,None,:]+translation-A[None,:,:])**2).sum(axis=2))
    residual=np.concatenate((d.min(axis=0),d.min(axis=1)));trim=np.sort(residual)[:int(len(residual)*.70)]
    return {'angle_deg':float(degrees),'translation_m':translation.tolist(),'trimmed_mean_residual_m':float(trim.mean()),
            'median_residual_m':float(np.median(residual)),'within_10cm_fraction':float((residual<.1).mean())}
fits=[fit(a) for a in range(-180,180)]
best=sorted(fits,key=lambda f:f['trimmed_mean_residual_m'])
distinct=[]
for f in best:
    if all(abs(math.degrees(math.atan2(math.sin(math.radians(f['angle_deg']-x['angle_deg'])),math.cos(math.radians(f['angle_deg']-x['angle_deg'])))))>12 for x in distinct):distinct.append(f)
    if len(distinct)==5:break
p=before['navigation']['pose'];q=after['navigation']['pose'];yaw=math.degrees(math.atan2(math.sin(q['a']-p['a']),math.cos(q['a']-p['a'])))
result={'before_stamp':before['scan_stamp'],'after_stamp':after['scan_stamp'],'before_point_count':len(A),'after_point_count':len(B),
        'external_turn_deg':-135.,'slam_turn_deg':yaw,'slam_shift_m':math.hypot(q['x']-p['x'],q['y']-p['y']),
        'fit_at_external_angle':fit(-135.),'fit_at_slam_angle':fit(yaw),'best_distinct_fits':distinct,
        'method':'Symmetric 70% trimmed nearest-point residual; fixed candidate yaw; translation limited to 0.15m; range 0.65-8m.',
        'motion_command_sent':False,'hypothesis_only':True}
(ROOT/'scan-fit.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
(ROOT/'scan-fit-sweep.json').write_text(json.dumps(fits,indent=2),encoding='utf-8')
print(json.dumps(result,ensure_ascii=False,indent=2))
