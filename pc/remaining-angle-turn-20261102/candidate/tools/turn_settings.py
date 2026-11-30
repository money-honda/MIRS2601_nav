"""Coarse timed turn, stop, then fresh LiDAR correction; edit and reload-motion.

Angles below are degrees. Profiles select commands below the motion_settings cap.
Timing uses separate physical degrees/second estimates, not the command value.
2026-11-02 candidate: remaining angle >=90 deg uses 1 rad/s, otherwise .4 rad/s.
Requires matching ESP32 slow-turn PWM support before enabling these profiles.
2026-10-31: user requested 1 rad/s and deferred output/physical-speed calibration.
Fast timing provisionally assumes degrees(1.0) per second; slow timing is also unmeasured.
The earlier PWM60 right-turn observation was about 135 degrees in 2.6121 seconds.
"""
import hashlib,json,math

STAGED_TURN_ENABLED = True
FAST_TURN_THRESHOLD_DEG = 90.0
FAST_TURN_ANGULAR_SPEED = 1.0
SLOW_TURN_ANGULAR_SPEED = 0.40
# Provisional timing at the slow PWM35 floor; not a measured physical rate.
SLOW_ESTIMATED_TURN_DEG_S = math.degrees(1.0) * 35.0 / 60.0
COARSE_TURN_START_DEG = 20.0
COARSE_TURN_REMAINDER_DEG = 10.0
COARSE_TURN_FRACTION = 0.80
COARSE_TURN_MAX_SECONDS = 3.0
COARSE_ESTIMATED_TURN_DEG_S = math.degrees(1.0)
FINE_ESTIMATED_TURN_DEG_S = SLOW_ESTIMATED_TURN_DEG_S
TURN_RATE_CALIBRATED = False
TURN_SETTLE_SECONDS = 0.50
TURN_POSE_WAIT_SECONDS = 5.0
TURN_OBSERVATION_MAX_AGE_SECONDS = 2.5
FINE_TURN_TOLERANCE_DEG = 3.0
FINE_TURN_FRACTION = 0.60
FINE_TURN_MIN_SECONDS = 0.10
FINE_TURN_MAX_SECONDS = 0.20
TURN_MAX_COARSE_PULSES = 4
TURN_MAX_FINE_PULSES = 8
TURN_MAX_ALIGNMENT_SECONDS = 15.0
TURN_MIN_PROGRESS_DEG = 0.50
TURN_MAX_NO_PROGRESS = 2
TURN_MAX_POSITION_SHIFT_M = 0.15

def validate(values):
    for key in ('enabled','rate_calibrated'):
        if type(values[key]) is not bool:raise ValueError('Turn switches must be True or False: '+key)
    for key,value in values.items():
        if key in ('enabled','rate_calibrated'):continue
        if type(value) not in (int,float) or not math.isfinite(value) or value<=0:
            raise ValueError('Turn setting must be finite and positive: '+key)
    if not 0<values['fine_tolerance_deg']<values['coarse_remainder_deg']<values['coarse_start_deg']<=180:
        raise ValueError('Require fine tolerance < coarse remainder < coarse trigger <= 180 degrees')
    if not values['coarse_start_deg']<=values['fast_threshold_deg']<=180:
        raise ValueError('Fast turn threshold must be between coarse start and 180 degrees')
    if not 0<values['slow_angular_speed']<values['fast_angular_speed']<=1.0:
        raise ValueError('Require 0 < slow turn speed < fast turn speed <= 1 rad/s')
    if not values['fine_min_seconds']<=values['fine_max_seconds']<=values['coarse_max_seconds']:
        raise ValueError('Require fine minimum <= fine maximum <= coarse maximum duration')
    if values['settle_seconds']>=values['pose_wait_seconds']:
        raise ValueError('Pose wait must exceed settling time')
    if values['observation_max_age_seconds']>2.5:
        raise ValueError('Post-stop observation age must not exceed existing localization freshness limit')
    for key in ('coarse_fraction','fine_fraction'):
        if values[key]>1:raise ValueError('Turn fractions must not exceed 1')
    for key in ('max_coarse_pulses','max_fine_pulses','max_no_progress'):
        if type(values[key]) is not int:raise ValueError('Turn pulse counts must be integers')
    return dict(values)

SETTINGS=validate(dict(enabled=STAGED_TURN_ENABLED,fast_threshold_deg=FAST_TURN_THRESHOLD_DEG,
    fast_angular_speed=FAST_TURN_ANGULAR_SPEED,slow_angular_speed=SLOW_TURN_ANGULAR_SPEED,
    slow_estimated_deg_s=SLOW_ESTIMATED_TURN_DEG_S,
    wheel_base_m=.397,pwm_gain=300.,slow_min_pwm=35.,fast_min_pwm=60.,max_pwm=100.,fast_wheel_speed=.15,
    coarse_start_deg=COARSE_TURN_START_DEG,
    coarse_remainder_deg=COARSE_TURN_REMAINDER_DEG,coarse_fraction=COARSE_TURN_FRACTION,
    coarse_max_seconds=COARSE_TURN_MAX_SECONDS,coarse_estimated_deg_s=COARSE_ESTIMATED_TURN_DEG_S,
    fine_estimated_deg_s=FINE_ESTIMATED_TURN_DEG_S,rate_calibrated=TURN_RATE_CALIBRATED,
    settle_seconds=TURN_SETTLE_SECONDS,pose_wait_seconds=TURN_POSE_WAIT_SECONDS,
    observation_max_age_seconds=TURN_OBSERVATION_MAX_AGE_SECONDS,
    fine_tolerance_deg=FINE_TURN_TOLERANCE_DEG,fine_fraction=FINE_TURN_FRACTION,
    fine_min_seconds=FINE_TURN_MIN_SECONDS,fine_max_seconds=FINE_TURN_MAX_SECONDS,
    max_coarse_pulses=TURN_MAX_COARSE_PULSES,max_fine_pulses=TURN_MAX_FINE_PULSES,
    max_alignment_seconds=TURN_MAX_ALIGNMENT_SECONDS,min_progress_deg=TURN_MIN_PROGRESS_DEG,
    max_no_progress=TURN_MAX_NO_PROGRESS,max_position_shift_m=TURN_MAX_POSITION_SHIFT_M))
TURN_SETTINGS_ID=hashlib.sha256(json.dumps(SETTINGS,sort_keys=True).encode()).hexdigest()
