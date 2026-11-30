"""Pure motion prediction and stopped-scan admission. No ROS or motor output."""
import math
from stopped_mapping_settings import (STOP_SETTLE_SECONDS,SCAN_HOLD_SECONDS,MAX_SCAN_AGE_SECONDS,
    DIAGNOSTIC_MAX_AGE_SECONDS,SAFE_COMMAND_MAX_AGE_SECONDS,PWM_SPEED_GAIN,WHEEL_BASE_M,
    RIGHT_TURN_RADIANS_PER_SECOND_AT_PWM60,LEFT_TURN_RADIANS_PER_SECOND_AT_PWM60)


class StoppedMapping:
    def __init__(self,initial_yaw=math.pi/2,use_encoders=False):
        self.x=self.y=0.;self.a=initial_yaw;self.use_encoders=use_encoders
        self.safe=None;self.diag=None;self.wheel_motion=None
        self.safe_at=self.diag_at=self.wheel_at=None
        self.updated=None;self.still_since=None;self.reason='waiting_output'
        self.v=self.w=0.;self.distance=self.turn=0.;self.position_variance=.0025;self.yaw_variance=.0025

    def safe_sample(self,values,now):
        self.advance(now)
        self.safe=tuple(values) if len(values)==2 and all(math.isfinite(v) for v in values) else None
        self.safe_at=now;self._refresh(now)

    def diagnostic(self,values,now):
        self.advance(now)
        valid=(len(values)>=13 and all(math.isfinite(values[i]) for i in (3,4,5,6,7,8,9,10,11,12)) and
               values[5]==1 and values[10]==1 and values[11]==1 and values[12]==float(self.use_encoders) and
               all(abs(values[i])<=255 for i in (6,7,8,9)))
        self.diag=tuple(values) if valid else None;self.diag_at=now;self._refresh(now)

    def wheel_sample(self,v,w,now):
        self.advance(now);self.wheel_motion=(v,w) if math.isfinite(v+w) else None
        self.wheel_at=now;self._refresh(now)

    def _state(self,now):
        if self.safe is None or self.diag is None or self.safe_at is None or self.diag_at is None:
            return False,False,'waiting_output'
        if not (0<=now-self.safe_at<=SAFE_COMMAND_MAX_AGE_SECONDS and 0<=now-self.diag_at<=DIAGNOSTIC_MAX_AGE_SECONDS):
            return False,False,'stale_output'
        if self.use_encoders and (self.wheel_motion is None or self.wheel_at is None or not 0<=now-self.wheel_at<=.4):
            return False,False,'waiting_wheel_motion'
        moving=(any(abs(v)>1e-6 for v in self.safe) or
                any(abs(self.diag[i])>1e-6 for i in (3,4,6,7,8,9)) or
                (self.use_encoders and (abs(self.wheel_motion[0])>.005 or abs(self.wheel_motion[1])>.01)))
        return True,moving,'moving' if moving else 'stopped'

    def _refresh(self,now):
        known,moving,reason=self._state(now)
        if not known or moving:self.still_since=None
        elif self.still_since is None:self.still_since=now
        self.reason=reason

    def predicted_twist(self,now):
        known,moving,_=self._state(now)
        if not known or not moving or not any(abs(v)>1e-6 for v in self.safe):return 0.,0.
        left,right=self.diag[6],self.diag[7]
        v=(left+right)/(2*PWM_SPEED_GAIN);w=(right-left)/(PWM_SPEED_GAIN*WHEEL_BASE_M)
        if left*right<0 and abs(left+right)<1e-6:
            rate=RIGHT_TURN_RADIANS_PER_SECOND_AT_PWM60 if w<0 else LEFT_TURN_RADIANS_PER_SECOND_AT_PWM60
            w=math.copysign(rate*abs(right-left)/120.,w)
        return v,w

    def advance(self,now):
        if self.updated is None:self.updated=now;self._refresh(now);return
        if now<self.updated:
            self.safe=self.diag=None;self.still_since=None;self.updated=now;self.v=self.w=0.;return
        # Never extend a held command beyond either source's freshness deadline.
        end=min(now,self.safe_at+SAFE_COMMAND_MAX_AGE_SECONDS if self.safe_at is not None else self.updated,
                self.diag_at+DIAGNOSTIC_MAX_AGE_SECONDS if self.diag_at is not None else self.updated)
        dt=max(0.,end-self.updated);v,w=self.predicted_twist(self.updated)
        if dt:
            da=w*dt
            if abs(w)>1e-9:
                self.x+=v/w*(math.sin(self.a+da)-math.sin(self.a))
                self.y+=v/w*(math.cos(self.a)-math.cos(self.a+da))
            else:self.x+=v*dt*math.cos(self.a);self.y+=v*dt*math.sin(self.a)
            self.a+=da;self.distance+=abs(v)*dt;self.turn+=abs(da)
            self.position_variance+=abs(v)*dt*.05+abs(da)*.001
            self.yaw_variance+=abs(da)*.05+abs(v)*dt*.01
        self.updated=now;self._refresh(now);self.v,self.w=self.predicted_twist(now)

    def admit(self,scan_stamp,scan_end,now):
        self.advance(now)
        if self.still_since is None:return False,self.reason
        if now-self.still_since<STOP_SETTLE_SECONDS:return False,'settling'
        if not all(math.isfinite(v) for v in (scan_stamp,scan_end,now)) or scan_end<scan_stamp:
            return False,'invalid_scan_time'
        if scan_stamp<self.still_since+STOP_SETTLE_SECONDS:return False,'scan_before_settled'
        if scan_stamp>now or scan_end>now:return False,'future_scan'
        if now-scan_stamp>MAX_SCAN_AGE_SECONDS:return False,'stale_scan'
        if now-scan_end<SCAN_HOLD_SECONDS:return False,'holding_scan'
        return True,'stationary'
