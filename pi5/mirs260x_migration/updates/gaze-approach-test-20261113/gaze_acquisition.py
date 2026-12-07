"""Associate one facing head ray with a unique verified LiDAR cluster up to 5m."""
import math,statistics

def acquire(points,config,head_box,max_camera_range=5.):
    x0,_,x1,_=head_box;margin=config.image_width*.065;values=[]
    for x,y in points:
        if not all(math.isfinite(v) for v in (x,y)) or x<=config.camera_x_m:continue
        distance=math.hypot(x,y);camera_distance=math.hypot(x-config.camera_x_m,y-config.camera_y_m)
        if not .6<=distance<=5.5 or camera_distance>max_camera_range:continue
        ray=math.atan2(y-config.camera_y_m,x-config.camera_x_m)-math.radians(config.camera_yaw_deg)
        if abs(ray)>math.radians(40):continue
        u=config.cx_px-config.fx_px*math.tan(ray)
        if x0-margin<=u<=x1+margin:values.append((distance,math.atan2(y,x)))
    values.sort();groups=[]
    for item in values:
        if not groups or item[0]-groups[-1][-1][0]>.08:groups.append([item])
        else:groups[-1].append(item)
    candidates=[]
    for group in groups:
        if len(group)<3 or group[-1][0]-group[0][0]>.22:continue
        distance=statistics.median(p[0] for p in group);bearing=statistics.median(p[1] for p in group)
        x,y=distance*math.cos(bearing),distance*math.sin(bearing)
        ray=math.atan2(y-config.camera_y_m,x-config.camera_x_m)-math.radians(config.camera_yaw_deg)
        centre_u=config.cx_px-config.fx_px*math.tan(ray)
        # Broad collection supports the body; the cluster centre must align to the head.
        if not x0-config.image_width*.02<=centre_u<=x1+config.image_width*.02:continue
        candidates.append(dict(distance_m=distance,bearing_rad=bearing,points=len(group),
            camera_distance_m=math.hypot(x-config.camera_x_m,y-config.camera_y_m),max_camera_range_m=max_camera_range))
    if not candidates:raise ValueError('顔の方向に5m以内のまとまったLiDAR反射がありません')
    # Several clusters along the face ray: the nearest one is the person; the ones behind are walls or bystanders.
    return min(candidates,key=lambda c:c['distance_m'])
