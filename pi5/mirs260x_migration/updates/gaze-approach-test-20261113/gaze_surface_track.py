"""Short, bounded LiDAR surface tracking after one identified face exposure.

This tracks a geometrically continuous reflection, not biometric identity.
Never reacquires a lost reflection or changes the selected camera identity.
"""
import math
import statistics


MAX_GAP_S=1.5  # longest scan gap still matched against the last position (was .5)
# The first match: acquire() centres on the head-column points only, this tracker on the whole body
# in a 12 degree window, so the two centres differ by about .10 m (field log 2026-12-07 17:40).
FIRST_MATCH_M=.15
# Bench run with the wheels lifted (set by ros_trial when MOTOR_CHECK): the body never moves and the person stands
# still, so the reflection is not matched at all; the target is the first fix moved by the commands (dead reckoning),
# which reaches the stop distance like a real approach. The real reflection would never get closer (8 s no-progress stop).
DEAD_RECKON=False
PENDING_S=.5  # wait at zero output for the same reflection this long (.35 before H4; ticks lag up to ~.33 s under load)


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
        self.hint=None  # camera bearing (rad, base_link) refreshed by the caller; None = camera has no current direction
        self.reacquired=0

    def reacquire(self,points,stamp,now):
        """Camera direction first: take the reflection the camera points at, or None."""
        expected=math.hypot(self.x,self.y);values=[]
        for x,y in points:
            if not all(math.isfinite(v) for v in (x,y)):continue
            r=math.hypot(x,y);b=math.atan2(y,x)
            if x>.25 and .6<=r<=5.5 and abs(r-expected)<=.8 and abs(math.atan2(math.sin(b-self.hint),math.cos(b-self.hint)))<=math.radians(8):
                values.append((r,b))
        values.sort();groups=[]
        for value in values:
            if not groups or value[0]-groups[-1][-1][0]>.08:groups.append([value])
            else:groups[-1].append(value)
        found=[]
        for g in groups:
            if len(g)<3 or g[-1][0]-g[0][0]>.22:continue
            r=statistics.median(p[0] for p in g);b=statistics.median(p[1] for p in g)
            if r*(max(p[1] for p in g)-min(p[1] for p in g))>.7:continue  # wider than a person: wall
            found.append((abs(r-expected),r,b,len(g)))
        if not found:return None
        _,r,b,n=min(found)
        print('GAPLOG reacquired by camera direction from=(%.2f,%.2f) to=(%.2f,%.2f) hint=%.1fdeg'%(self.x,self.y,r*math.cos(b),r*math.sin(b),math.degrees(self.hint)),flush=True)
        self.x,self.y,self.points=r*math.cos(b),r*math.sin(b),n
        self.last_stamp=stamp;self.frames=0;self.reacquired+=1  # frames=0: output stays zero for 3 scans
        return self.status(now)

    def fail(self,message):
        self.failed=not DEAD_RECKON  # bench (HD): the caller logs the error and the next update goes on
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
        if dt>MAX_GAP_S and not DEAD_RECKON:
            status=self.reacquire(points,stamp,now) if self.hint is not None else None
            if status is not None:return status
            self.fail('LiDAR tracking gap')
        # Command-based compensation is provisional; large disagreement stops.
        mdt=dt if dt<=.5 else 0.  # the current command says nothing about a long gap
        a=-angular*mdt;c,s=math.cos(a),math.sin(a)
        x0=self.x-linear*mdt;y0=self.y
        predicted=(c*x0-s*y0,s*x0+c*y0)
        if DEAD_RECKON:
            self.x,self.y=predicted;self.last_stamp=stamp;self.frames+=1
            return self.status(now)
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
            if math.dist(point,predicted)>(.08 if self.last_stamp is not None else FIRST_MATCH_M)+.6*dt:continue
            candidates.append((math.dist(point,predicted),point,len(group)))
        candidates.sort()
        def diag(tag):
            ok=[q for q in points if all(math.isfinite(v) for v in q)]
            near=min(ok,key=lambda q:math.dist(q,predicted),default=None)
            wide=sum(1 for x,y in ok if abs(math.hypot(x,y)-expected)<=.5 and abs(math.atan2(math.sin(math.atan2(y,x)-angle),math.cos(math.atan2(y,x)-angle)))<=math.radians(25))
            print('GAPLOG %s dt=%.3f lin=%.2f ang=%.2f pred_r=%.2f pred_b=%.1fdeg pts=%d win=%d wide=%d groups=%s cands=%s nearest=%s'%(tag,dt,linear,angular,expected,math.degrees(angle),len(ok),len(values),wide,
                [(len(g),round(g[-1][0]-g[0][0],2),round(math.dist((statistics.median(p[0] for p in g)*math.cos(statistics.median(p[1] for p in g)),statistics.median(p[0] for p in g)*math.sin(statistics.median(p[1] for p in g))),predicted),2)) for g in groups],
                [(round(q[0],2),q[2]) for q in candidates],None if near is None else (round(math.dist(near,predicted),2),round(math.hypot(*near),2),round(math.degrees(math.atan2(near[1],near[0])),1))),flush=True)
        if not candidates:
            if self.hint is not None:
                status=self.reacquire(points,stamp,now)
                if status is not None:return status
            diag('lost' if not(self.last_stamp is not None and now-self.last_stamp<=PENDING_S) else 'pending-none')
            if self.last_stamp is not None and now-self.last_stamp<=PENDING_S:
                raise ReflectionPending('Wait at zero output for the same reflection')
            self.fail('Tracked person reflection was lost')
        if len(candidates)>1:
            best,second=candidates[:2]
            certain=(self.last_stamp is not None and best[0]<=.06+.3*dt and second[0]-best[0]>=.06)
            if not certain and self.hint is not None:
                err=lambda c:abs(math.atan2(math.sin(math.atan2(c[1][1],c[1][0])-self.hint),math.cos(math.atan2(c[1][1],c[1][0])-self.hint)))
                ranked=sorted(candidates,key=err)
                if err(ranked[0])<=math.radians(4) and err(ranked[1])-err(ranked[0])>=math.radians(2):
                    candidates=ranked;certain=True  # the camera picks the one it points at
            if not certain:
                diag('ambiguous')
                if self.last_stamp is not None and now-self.last_stamp<=PENDING_S:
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
