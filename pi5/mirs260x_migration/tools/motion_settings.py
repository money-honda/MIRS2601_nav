"""Edit these settings, then run: bash tools/mirs-command.sh reload-motion.

Linear speeds are requested metres/second; angular speed is radians/second.
These are not measured speed guarantees in open-loop mode.
The minimum is a running target; zero stops and acceleration remain possible.
The stop switch controls LiDAR proximity stops AND obstacle avoidance in the
route planner. Mapping and obstacle display are unchanged. Scan/communication
faults, manual stop and reverse prohibition remain enabled.
"""

# True: stop for nearby objects. False: bypass proximity stops for drive checks.
OBSTACLE_STOP_ENABLED = False

# Running target limits [m/s]. Keep 0 < MIN_LINEAR_SPEED <= MAX_LINEAR_SPEED.
MIN_LINEAR_SPEED = 0.10
MAX_LINEAR_SPEED = 0.10

# Shared turning ceiling [rad/s], applied by navigation and the output guard.
# This is a maximum, not a minimum starting output. Keep it finite and positive.
MAX_ANGULAR_SPEED = 0.60

# Minimum nonzero target during in-place turns only [rad/s].
# Set 0.0 to disable. Stops and gentle steering do not receive this minimum.
# Provisional: actual wheel speed is not measured in open-loop mode.
MIN_TURN_ANGULAR_SPEED = 0.20

# Heading error thresholds [rad]. 0.25 is about 14.3 degrees;
# 0.02 is about 1.1 degrees. These retain the previous transition conditions.
TURN_IN_PLACE_THRESHOLD_RAD = 0.25
HEADING_TOLERANCE_RAD = 0.02


def validate(obstacle_stop,minimum,maximum,angular_maximum,angular_minimum=0.,
             turning_threshold=.25,heading_tolerance=.02):
    import math
    if type(obstacle_stop) is not bool:
        raise ValueError('OBSTACLE_STOP_ENABLED must be True or False')
    if any(type(v) not in (int,float) or not math.isfinite(v) for v in (minimum,maximum)):
        raise ValueError('Speed limits must be finite numbers in m/s')
    if not 0 < minimum <= maximum:
        raise ValueError('Require 0 < MIN_LINEAR_SPEED <= MAX_LINEAR_SPEED')
    if (type(angular_maximum) not in (int,float) or
            not math.isfinite(angular_maximum) or angular_maximum<=0):
        raise ValueError('MAX_ANGULAR_SPEED must be finite and positive in rad/s')
    if (type(angular_minimum) not in (int,float) or
            not math.isfinite(angular_minimum) or not 0<=angular_minimum<=angular_maximum):
        raise ValueError('Require 0 <= MIN_TURN_ANGULAR_SPEED <= MAX_ANGULAR_SPEED')
    if (any(type(v) not in (int,float) or not math.isfinite(v)
            for v in (turning_threshold,heading_tolerance)) or
            not 0<heading_tolerance<turning_threshold<=math.pi):
        raise ValueError('Require 0 < HEADING_TOLERANCE_RAD < TURN_IN_PLACE_THRESHOLD_RAD <= pi')
    return {'obstacle_stop_enabled':obstacle_stop,'min_linear_speed_mps':float(minimum),
            'max_linear_speed_mps':float(maximum),'max_angular_speed_rad_s':float(angular_maximum),
            'min_turn_angular_speed_rad_s':float(angular_minimum),
            'turn_in_place_threshold_rad':float(turning_threshold),'heading_tolerance_rad':float(heading_tolerance)}


import hashlib,json
SETTINGS=validate(OBSTACLE_STOP_ENABLED,MIN_LINEAR_SPEED,MAX_LINEAR_SPEED,MAX_ANGULAR_SPEED,
                  MIN_TURN_ANGULAR_SPEED,TURN_IN_PLACE_THRESHOLD_RAD,HEADING_TOLERANCE_RAD)
MOTION_SETTINGS_ID=hashlib.sha256(json.dumps(SETTINGS,sort_keys=True).encode()).hexdigest()
