"""Surface range in a camera-selected direction. No leg/person shape classifier.

Horizontal body-box projection is coarse. Reference range and subsequent
face-size/temporal consistency reject unrelated depths. Original scan points
still reach the independent obstacle guard, including points below 60 cm.
"""
import math
import statistics


def measure(ranges,amin,increment,rmin,rmax,laser,config,body_box,predicted,previous=None,dt=0.):
    if not isinstance(body_box,(list,tuple)) or len(body_box)!=4:
        raise ValueError('Camera body rectangle is required')
    if not all(type(v) in (int,float) and math.isfinite(v) for v in body_box):
        raise ValueError('Invalid camera body rectangle')
    x0,y0,x1,y1=body_box
    if not (0<=x0<x1<=config.image_width and 0<=y0<y1<=config.image_height):
        raise ValueError('Camera body rectangle outside image')
    if not math.isfinite(predicted) or not .6<=predicted<=5:raise ValueError('Invalid range prediction')
    values=[];margin=config.image_width*.065
    for i,d in enumerate(ranges):
        if not math.isfinite(d) or not rmin<=d<=rmax:continue
        a=laser['a']+amin+i*increment
        x=laser['x']+d*math.cos(a);y=laser['y']+d*math.sin(a)
        if x<=config.camera_x_m:continue
        distance=math.hypot(x,y)
        if not .6<=distance<=5 or abs(distance-predicted)>.35:continue
        if previous is not None and abs(distance-previous)>.20+1.5*min(.5,max(0.,dt)):continue
        bearing=math.atan2(y-config.camera_y_m,x-config.camera_x_m)-math.radians(config.camera_yaw_deg)
        if abs(bearing)>math.radians(40):continue
        u=config.cx_px-config.fx_px*math.tan(bearing)
        if x0-margin<=u<=x1+margin:values.append(distance)
    values.sort();groups=[]
    for value in values:
        if not groups or value-groups[-1][-1]>.10:groups.append([value])
        else:groups[-1].append(value)
    candidates=[]
    for group in groups:
        if len(group)<3 or group[-1]-group[0]>.25:continue
        distance=statistics.median(group)
        score=abs(distance-predicted)+(abs(distance-previous)*.5 if previous is not None else 0.)
        candidates.append((score,distance,len(group)))
    candidates.sort()
    if not candidates:raise ValueError('人物の方向で距離を測れる点群がありません')
    if len(candidates)>1 and candidates[1][0]-candidates[0][0]<.12:
        raise ValueError('人物方向の距離が複数あり特定できません')
    return dict(distance_m=candidates[0][1],points=candidates[0][2],candidates=len(candidates))
