"""Compare an externally measured angle with telemetry time, never inferred RPM."""
import argparse,json,math,statistics
from pathlib import Path

def analyze(rows,angle_deg=None):
    diag=[r for r in rows if r['kind']=='diag' and len(r['data'])>=13]
    elapsed=0.;segments=[];gaps=[];left=[];right=[];signs=set();last_sign=0
    for a,b in zip(diag,diag[1:]):
        d=a['data'];l,r=d[6:8];dt=b['monotonic']-a['monotonic']
        active=all(v is not None for v in (l,r,d[8],d[9])) and l*r<0 and min(d[8],d[9])>0
        sign=1 if active and r>0 else -1 if active else 0
        if active:
            if dt>.25:gaps.append(dt)
            elapsed+=dt;left.append(d[8]);right.append(d[9]);signs.add(sign)
            if last_sign!=sign:segments.append({'start_at':a['at'],'direction':'left' if sign>0 else 'right'})
        last_sign=sign
    result={'pwm_output_seconds':elapsed,'segments':segments,'direction_count':len(signs),
            'left_pwm_min_max':[min(left),max(left)] if left else None,
            'right_pwm_min_max':[min(right),max(right)] if right else None,
            'telemetry_gaps_during_turn_seconds':gaps,'external_angle_deg':angle_deg,
            'rate_calibrated':False,'note':'Time derives from received ESP PWM telemetry; includes sampling uncertainty.'}
    if angle_deg is not None:
        if not math.isfinite(angle_deg) or angle_deg<0:raise ValueError('External angle must be finite and nonnegative')
        result['measured_average_deg_s']=angle_deg/elapsed if elapsed>0 else None
        result['suitable_single_direction_trial']=elapsed>.5 and len(signs)==1 and len(segments)==1 and not gaps and angle_deg>0
    return result

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('file',type=Path);p.add_argument('--angle-deg',type=float);a=p.parse_args()
    rows=[json.loads(l) for l in a.file.read_text().splitlines() if l.strip()]
    result=analyze(rows,a.angle_deg)
    a.file.with_suffix('.analysis.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print(json.dumps(result,ensure_ascii=False,indent=2))
