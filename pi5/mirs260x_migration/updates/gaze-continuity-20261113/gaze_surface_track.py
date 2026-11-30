"""Short, bounded LiDAR surface tracking after one identified face exposure.

This tracks a geometrically continuous reflection, not biometric identity.
Never reacquires a lost reflection or changes the selected camera identity.
"""
import math
import statistics


class ReflectionPending(Exception):pass


class SurfaceTrack:
    def __init__(self,source,person_id,stamp,distance,bearing):
        if not source or not person_id:raise ValueError('An identified person is required')
        if not all(math.isfinite(v) for v in (stamp,distance,bearing)) or not .6<=distance<=5.5:
            raise ValueError('Invalid initial target')
        self.source,self.person_id=source,person_id
        self.created=stamp;self.last_stamp=None;self.frames=0
        self.x=distance*math.cos(bearing);self.y=distance*math.sin(bearing)
        self.failed=False

    def fail(self,message):
        self.failed=True
        raise ValueError(message)

    def context(self,source,person_id):
        if self.failed:raise ValueError('Tracking already ended; a new look is required')
        if (source,person_id)!=(self.source,self.person_id):self.fail('Selected person or camera session changed')

    def update(self,points,stamp,now,linear=0.,angular=0.):
        if self.failed:raise ValueError('Tracking already ended; a new look is required')
        if not all(math.isfinite(v) for v in (stamp,now,linear,angular)):
            self.fail('Invalid tracking time or motion')
        if not -.1<=now-stamp<=.5:self.fail('LiDAR target data is stale')
        if self.last_stamp is not None:
            if stamp<self.last_stamp:self.fail('LiDAR replay')
            if stamp==self.last_stamp:return self.status(now)
        dt=0. if self.last_stamp is None else stamp-self.last_stamp
        if dt>.5:self.fail('LiDAR tracking gap')
        # Command-based compensation is provisional; large disagreement stops.
        a=-angular*dt;c,s=math.cos(a),math.sin(a)
        x0=self.x-linear*dt;y0=self.y
        predicted=(c*x0-s*y0,s*x0+c*y0)
        expected=math.hypot(*predicted);angle=math.atan2(predicted[1],predicted[0])
        values=[]
        for x,y in points:
            if not all(math.isfinite(v) for v in (x,y)):continue
            r=math.hypot(x,y);b=math.atan2(y,x)
            delta=math.atan2(math.sin(b-angle),math.cos(b-angle))
            if x>.25 and .6<=r<=5.5 and abs(r-expected)<=.18 and abs(delta)<=math.radians(12):
                values.append((r,b))
        values.sort();groups=[]
        for value in values:
            if not groups or value[0]-groups[-1][-1][0]>.08:groups.append([value])
            else:groups[-1].append(value)
        candidates=[]
        for group in groups:
            if len(group)<3 or group[-1][0]-group[0][0]>.22:continue
            r=statistics.median(p[0] for p in group);b=statistics.median(p[1] for p in group)
            point=(r*math.cos(b),r*math.sin(b))
            if math.dist(point,predicted)>.08+.6*dt:continue
            candidates.append((math.dist(point,predicted),point,len(group)))
        candidates.sort()
        if not candidates:
            if self.last_stamp is not None and now-self.last_stamp<=.35:
                raise ReflectionPending('Wait at zero output for the same reflection')
            self.fail('Tracked person reflection was lost')
        if len(candidates)>1:
            best,second=candidates[:2]
            certain=(self.last_stamp is not None and best[0]<=.06+.3*dt and second[0]-best[0]>=.06)
            if not certain:
                if self.last_stamp is not None and now-self.last_stamp<=.35:
                    raise ReflectionPending('Ambiguous reflections; wait at zero output')
                self.fail('複数の反射があり対象を特定できません')
        _,(self.x,self.y),self.points=candidates[0]
        self.last_stamp=stamp;self.frames+=1
        return self.status(now)

    def status(self,now):
        return dict(person_id=self.person_id,distance_m=math.hypot(self.x,self.y),
            bearing_rad=math.atan2(self.y,self.x),frames=self.frames,
            scan_age_s=None if self.last_stamp is None else now-self.last_stamp,
            confirmed_once=True,face_required=False,tracking_failed=self.failed)

    def image_error(self,config):
        bearing=math.atan2(self.y-config.camera_y_m,self.x-config.camera_x_m)-math.radians(config.camera_yaw_deg)
        u=config.cx_px-config.fx_px*math.tan(bearing)
        return (u-config.image_width/2)/(config.image_width/2)
