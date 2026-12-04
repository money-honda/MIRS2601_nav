"""Camera finds the selected person; only measured laser ranges stop approach."""
from dataclasses import dataclass
import math

@dataclass(frozen=True)
class ApproachSettings:
    linear_mps: float = .20
    angular_rps: float = 1.0
    # LiDAR centre to the selected person's measured reflection surface.
    # Stop on the first reading at/below this value; no position fine-tuning.
    stop_distance_m: float = 1.0
    reference_distance_m: float = 1.50
    max_duration_s: float | None = None
    alignment_error: float = .06
    turn_pulse_s: float = .10
    turn_settle_s: float = .10

    def __post_init__(self):
        if not all(type(v) in (int,float) and math.isfinite(v) for k,v in self.__dict__.items() if not (k=='max_duration_s' and v is None)):
            raise ValueError('Approach settings must be finite numbers')
        if not (.03<=self.linear_mps<=.20 and .05<=self.angular_rps<=1.0):raise ValueError('Invalid approach output limits')
        if not (1.0<=self.stop_distance_m<self.reference_distance_m<=3.):raise ValueError('Invalid measured distances')
        if not ((self.max_duration_s is None or 1<=self.max_duration_s<=30) and .02<=self.alignment_error<=.10):raise ValueError('Invalid duration or alignment')
        if not (.04<=self.turn_pulse_s<=.15 and .05<=self.turn_settle_s<=.5):raise ValueError('Invalid turn pulse')

class TurnPulse:
    """Never keep turning on one delayed image: pulse, stop, await a later exposure."""
    def __init__(self,settings):
        self.settings=settings;self.until=None;self.wait_capture_after=None;self.angular=0.
    def command(self,error,capture_stamp,now):
        s=self.settings
        if self.until is not None:
            if now<self.until:return 0.,self.angular
            self.wait_capture_after=self.until+s.turn_settle_s;self.until=None
            return 0.,0.
        if self.wait_capture_after is not None:
            if capture_stamp<=self.wait_capture_after:return 0.,0.
            self.wait_capture_after=None
        if abs(error)<=s.alignment_error:return s.linear_mps,0.
        self.angular=math.copysign(s.angular_rps,-error);self.until=now+s.turn_pulse_s
        return 0.,self.angular
