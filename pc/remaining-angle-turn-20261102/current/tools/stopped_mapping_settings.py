"""Stopped-scan mapping and provisional motion prediction settings."""
import hashlib,json,math

STOPPED_ONLY_MAPPING = True
STOP_SETTLE_SECONDS = .50
SCAN_HOLD_SECONDS = .15
MAX_SCAN_AGE_SECONDS = .50
DIAGNOSTIC_MAX_AGE_SECONDS = .40
SAFE_COMMAND_MAX_AGE_SECONDS = .30
DRIVE_SEGMENT_SECONDS = .75
STOP_ALIGNMENT_TIMEOUT_SECONDS = 6.0
PWM_SPEED_GAIN = 300.0
WHEEL_BASE_M = .397
# Only the right in-place turn has been measured: 343 and 344 degrees in 2*pi s.
RIGHT_TURN_RADIANS_PER_SECOND_AT_PWM60 = math.radians(343.5)/(2*math.pi)
LEFT_TURN_RADIANS_PER_SECOND_AT_PWM60 = 1.0  # provisional, not measured

SETTINGS={name:value for name,value in tuple(globals().items()) if name.isupper() and isinstance(value,(bool,int,float))}
if not (.1<=STOP_SETTLE_SECONDS<=2 and .05<=SCAN_HOLD_SECONDS<MAX_SCAN_AGE_SECONDS<=.5 and
        .1<=DRIVE_SEGMENT_SECONDS<=1 and 2<=STOP_ALIGNMENT_TIMEOUT_SECONDS<=10):
    raise ValueError('Invalid stopped-mapping timing settings')
SETTINGS_ID=hashlib.sha256(json.dumps(SETTINGS,sort_keys=True).encode()).hexdigest()
