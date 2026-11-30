"""One bounded nominal rotation; elapsed command time is not measured yaw."""
import math

# Two right full-turn trials at angular command -1 rad/s and PWM magnitude 60:
# nominal 2*pi seconds produced 343 and 344 degrees, observed on the floor.
# Apply this provisional correction only to that measured full-turn condition.
RIGHT_FULL_TURN_REFERENCE_DEGREES = (343.0, 344.0)
RIGHT_FULL_TURN_REFERENCE_SECONDS = 2 * math.pi
RIGHT_FULL_TURN_SECONDS = (RIGHT_FULL_TURN_REFERENCE_SECONDS * 360.0 /
                           (sum(RIGHT_FULL_TURN_REFERENCE_DEGREES) /
                            len(RIGHT_FULL_TURN_REFERENCE_DEGREES)))


class TimedRotation:
    MAX_SECONDS = 8.0
    MAX_TICK_GAP = .25

    def __init__(self, degrees, angular_limit):
        if type(degrees) not in (int, float) or not math.isfinite(degrees) or not 1 <= abs(degrees) <= 360:
            raise ValueError('回転角度は左右1〜360°で指定してください')
        if not math.isfinite(angular_limit) or not 0 < angular_limit <= 1.0:
            raise ValueError('回転試験は角速度1rad/s以下の設定が必要です')
        self.degrees = degrees
        self.angular = math.copysign(angular_limit, degrees)
        self.duration = abs(math.radians(degrees) / self.angular)
        self.timing_corrected = degrees == -360 and angular_limit == 1.0
        if self.timing_corrected:
            self.duration = RIGHT_FULL_TURN_SECONDS
        if self.duration > self.MAX_SECONDS:
            raise ValueError('回転試験の指令時間は8秒以内にしてください')
        self.begin = self.last = None
        self.done = False

    def command(self, now):
        if not math.isfinite(now):
            raise ValueError('回転試験の時刻が不正です')
        if self.done:
            return 0.0
        if self.begin is None:
            self.begin = self.last = now
        if now < self.last or now-self.last > self.MAX_TICK_GAP:
            self.done = True
            raise ValueError('回転試験の制御が遅延したため停止しました')
        self.last = now
        if now-self.begin >= self.duration:
            self.done = True
            return 0.0
        return self.angular

    def status(self, now):
        return {'requested_degrees': self.degrees, 'angular_command_rad_s': self.angular,
                'nominal_duration_s': self.duration, 'actual_angle_measured': False,
                'timing_correction_applied': self.timing_corrected,
                'timing_calibration_provisional': self.timing_corrected,
                'reference_observed_degrees': list(RIGHT_FULL_TURN_REFERENCE_DEGREES) if self.timing_corrected else [],
                'elapsed_s': 0.0 if self.begin is None else min(max(0., now-self.begin), self.duration),
                'done': self.done}
