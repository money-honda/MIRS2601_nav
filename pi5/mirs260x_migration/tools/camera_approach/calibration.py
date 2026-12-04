"""Fit measured horizontal camera/LiDAR alignment; no guessed motion calibration."""
import math
import statistics


def fit(samples,camera_x=.255,camera_y=-.005,cx=320.):
    if len(samples)<15:raise ValueError('At least 15 observations are required')
    if len({(s['source'],s['person_id']) for s in samples})!=1:
        raise ValueError('Calibration must use one camera session and one person')
    labels={s['label'] for s in samples}
    if len(labels)<3 or any(sum(s['label']==label for s in samples)<5 for label in labels):
        raise ValueError('Five distinct frames at each of three positions are required')
    first=samples[0]['pose']
    for s in samples:
        values=[s[k] for k in ('x','y','u','yaw','pitch')]+s['pose']
        if not all(type(v) in (int,float) and math.isfinite(v) for v in values):raise ValueError('Nonfinite sample')
        if math.dist(s['pose'][:2],first[:2])>.03 or abs(math.atan2(math.sin(s['pose'][2]-first[2]),math.cos(s['pose'][2]-first[2])))>.03:
            raise ValueError('Robot moved during stationary calibration')
    unique={(s['source'],s['stamp']) for s in samples}
    if len(unique)!=len(samples):raise ValueError('Repeated inference observations')
    beta=[math.atan2(s['y']-camera_y,s['x']-camera_x) for s in samples]
    means=[statistics.median(b for b,s in zip(beta,samples) if s['label']==label) for label in labels]
    if max(means)-min(means)<math.radians(15):raise ValueError('Move farther left/right for angular coverage')
    best=None
    for step in range(-3000,3001):
        yaw=math.radians(step/100.)
        tangent=[math.tan(b-yaw) for b in beta]
        denom=sum(t*t for t in tangent)
        if denom<1e-8:continue
        fx=sum(t*(cx-s['u']) for t,s in zip(tangent,samples))/denom
        if not 200<=fx<=1400:continue
        errors=[cx-fx*t-s['u'] for t,s in zip(tangent,samples)]
        rms=math.sqrt(sum(e*e for e in errors)/len(errors))
        if best is None or rms<best[0]:best=(rms,yaw,fx,max(map(abs,errors)))
    if best is None or best[0]>12 or best[3]>25:raise ValueError('Alignment fit is inconsistent; do not enable motion')
    rms,yaw,fx,maximum=best
    centre=[s for s in samples if s['label']=='centre']
    if len(centre)<5:raise ValueError('Centre reference is required')
    return dict(fx_px=fx,cx_px=cx,camera_x_m=camera_x,camera_y_m=camera_y,camera_yaw_deg=math.degrees(yaw),
                neutral_head_yaw_deg=statistics.median(s['yaw'] for s in centre),
                neutral_head_pitch_deg=statistics.median(s['pitch'] for s in centre)),dict(
                    samples=len(samples),positions=sorted(labels),rms_pixels=rms,max_error_pixels=maximum,
                    angular_span_deg=math.degrees(max(means)-min(means)))


def validate(samples,config):
    if len(samples)<5:raise ValueError('Five independent validation frames are required')
    errors=[]
    for s in samples:
        observed=math.atan2(config['cx_px']-s['u'],config['fx_px'])
        predicted=math.atan2(s['y']-config['camera_y_m'],s['x']-config['camera_x_m'])-math.radians(config['camera_yaw_deg'])
        errors.append(abs(math.degrees(math.atan2(math.sin(predicted-observed),math.cos(predicted-observed)))))
    if max(errors)>3:raise ValueError('Independent validation exceeds 3 degrees')
    return dict(validation_frames=len(samples),validation_max_error_deg=max(errors))
