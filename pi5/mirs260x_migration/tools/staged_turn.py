"""No ROS: timed angular pulses separated by explicit post-stop observations."""
import math
from turn_settings import SETTINGS,validate

def wrap(angle):return math.atan2(math.sin(angle),math.cos(angle))

def turn_profile(error,limit,settings=None):
    s=SETTINGS if settings is None else settings
    if not math.isfinite(error) or not math.isfinite(limit) or limit<=0:
        raise ValueError('旋回の角度・速度を確認してください')
    error=wrap(error)
    fast=abs(error)+1e-12>=math.radians(s['fast_threshold_deg'])
    speed=min(limit,s['fast_angular_speed'] if fast else s['slow_angular_speed'])
    # The firmware PWM floor, rather than the requested rad/s alone,
    # determines the provisional physical rate. A lower global cap must
    # not lengthen a pulse while the motor still sits on the same floor.
    wheel=s['wheel_base_m']*speed/2
    high=wheel>=s['fast_wheel_speed']
    floor=s['fast_min_pwm'] if high else s['slow_min_pwm']
    pwm=min(s['max_pwm'],max(floor,wheel*s['pwm_gain']))
    rate=s['coarse_estimated_deg_s'] if high else s['slow_estimated_deg_s']
    return ('fast' if fast else 'slow'),math.copysign(speed,error),rate*pwm/floor
def bearing_error(pose,target):
    if not all(math.isfinite(v) for v in (*target,pose['x'],pose['y'],pose['a'])):
        raise ValueError('目標方向を確認できません')
    return wrap(math.atan2(target[1]-pose['y'],target[0]-pose['x'])-pose['a'])

class StagedTurn:
    def __init__(self,settings=None):
        self.settings=validate(SETTINGS if settings is None else settings);self.reset()
    def reset(self):
        self.phase='idle';self.error=None;self.started=None;self.stopped_at=None
        self.coarse_count=self.fine_count=self.no_progress=0;self.angular=0.
        self.attempted=False;self.pulse_seconds=0.
        self.speed_profile=None
    def active(self):return self.phase in ('coarse','fine','settling')
    def start(self,error,heading,now,speed):
        if not all(math.isfinite(v) for v in (error,heading,now,speed)) or speed<=0:
            raise ValueError('旋回角度・速度の設定を確認してください')
        self.reset();self.started=now;self.speed_limit=speed
        self._pulse(error,heading,now)
    def _pulse(self,error,heading,now,previous_rate=None):
        self.error=wrap(error);s=self.settings
        if abs(self.error)<=math.radians(s['fine_tolerance_deg']):
            self.phase='done';self.angular=0.;return
        self.speed_profile,angular,estimated_rate=turn_profile(self.error,self.speed_limit,s)
        if abs(self.error)>=math.radians(s['coarse_start_deg']):
            self.coarse_count+=1
            if self.coarse_count>s['max_coarse_pulses']:raise ValueError('大まかな旋回の回数上限に達したため停止しました')
            angle=min(abs(self.error)*s['coarse_fraction'],abs(self.error)-math.radians(s['coarse_remainder_deg']))
            duration=min(s['coarse_max_seconds'],angle/math.radians(estimated_rate))
            self.phase='coarse'
        else:
            self.fine_count+=1
            if self.fine_count>s['max_fine_pulses']:raise ValueError('残角補正の回数上限に達しても許容角度に収まらないため停止しました')
            fine_rate=s['fine_estimated_deg_s']*estimated_rate/s['slow_estimated_deg_s']
            if previous_rate is not None:
                previous_angular,measured_rate=previous_rate
                # Use a settled LiDAR observation only for the same turn command.
                if math.isclose(angular,previous_angular) and .5*fine_rate<=measured_rate<=1.5*fine_rate:
                    fine_rate=measured_rate
            duration=max(s['fine_min_seconds'],abs(self.error)*s['fine_fraction']/math.radians(fine_rate))
            if duration>s['fine_max_seconds']+1e-9:
                raise ValueError('残角を一度に回す時間が上限を超えるため停止しました。旋回設定を確認してください')
            self.phase='fine'
        self.angular=angular;self.pulse_seconds=duration
        self.deadline=None;self.pulse_heading=heading;self.attempted=True;self.stopped_at=None
    def command(self,now):
        if not math.isfinite(now):raise ValueError('旋回の時刻を確認できません')
        if self.active() and now-self.started>self.settings['max_alignment_seconds']:
            raise ValueError('向き合わせの時間上限に達したため停止しました')
        if self.phase in ('coarse','fine'):
            if self.deadline is None:self.deadline=now+self.pulse_seconds
            if now+1e-9>=self.deadline:
                self.phase='settling';self.stopped_at=now
        if self.phase=='settling':
            if now-self.stopped_at>self.settings['pose_wait_seconds']:
                raise ValueError('停止後の新しいLiDAR姿勢を確認できないため停止しました')
            return 0.
        return self.angular if self.phase in ('coarse','fine') else 0.
    def interrupt(self,now):
        self.phase='settling';self.stopped_at=now;self.attempted=False
    def can_observe(self,now):
        return self.phase=='settling' and now-self.stopped_at>=self.settings['settle_seconds']
    def observe(self,error,heading,now):
        self.command(now)
        if not self.can_observe(now):raise ValueError('旋回停止後の待ち時間が必要です')
        if not all(math.isfinite(v) for v in (error,heading)):raise ValueError('LiDARの姿勢を確認できません')
        previous_rate=None
        if self.attempted:
            progress=wrap(heading-self.pulse_heading)
            self.no_progress=self.no_progress+1 if abs(progress)<math.radians(self.settings['min_progress_deg']) else 0
            if self.no_progress>=self.settings['max_no_progress']:
                raise ValueError('旋回後も向きの変化を確認できないため停止しました')
            if progress*self.angular<0 and abs(progress)>math.radians(5.):
                raise ValueError('旋回方向とLiDARの姿勢変化が一致しないため停止しました')
        if abs(self.error)<math.radians(self.settings['coarse_start_deg']):
            remaining=abs(wrap(error))
            if remaining>math.radians(self.settings['fine_tolerance_deg']):
                if not self.attempted:
                    raise ValueError('残角補正が中断されたため停止しました。障害物やLiDARの状態を確認してください')
                minimum=math.radians(self.settings['min_progress_deg'])
                if abs(progress)<minimum or progress*self.angular<=0 or abs(self.error)-remaining<minimum:
                    raise ValueError('補正後に目標方向へ近づいたことを確認できないため停止しました')
                previous_rate=(self.angular,math.degrees(abs(progress))/self.pulse_seconds)
        self._pulse(error,heading,now,previous_rate)
