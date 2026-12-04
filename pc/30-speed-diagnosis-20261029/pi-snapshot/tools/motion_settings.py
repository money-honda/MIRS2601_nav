"""Edit these three settings, then run: bash tools/mirs-command.sh reload-motion.

Speeds are requested metres/second, not measured wheel speed in open-loop mode.
The minimum is a running target; zero stops and acceleration remain possible.
The stop switch controls LiDAR proximity stops AND obstacle avoidance in the
route planner. Mapping and obstacle display are unchanged. Scan/communication
faults, manual stop and reverse prohibition remain enabled.
"""

# True: stop for nearby objects. False: bypass proximity stops for drive checks.
OBSTACLE_STOP_ENABLED = False

# Running target limits [m/s]. Keep 0 < MIN_LINEAR_SPEED <= MAX_LINEAR_SPEED.
MIN_LINEAR_SPEED = 0.30
MAX_LINEAR_SPEED = 0.30


def validate(obstacle_stop,minimum,maximum):
    import math
    if type(obstacle_stop) is not bool:
        raise ValueError('OBSTACLE_STOP_ENABLED must be True or False')
    if any(type(v) not in (int,float) or not math.isfinite(v) for v in (minimum,maximum)):
        raise ValueError('Speed limits must be finite numbers in m/s')
    if not 0 < minimum <= maximum:
        raise ValueError('Require 0 < MIN_LINEAR_SPEED <= MAX_LINEAR_SPEED')
    return {'obstacle_stop_enabled':obstacle_stop,'min_linear_speed_mps':float(minimum),
            'max_linear_speed_mps':float(maximum)}


import hashlib,json
SETTINGS=validate(OBSTACLE_STOP_ENABLED,MIN_LINEAR_SPEED,MAX_LINEAR_SPEED)
MOTION_SETTINGS_ID=hashlib.sha256(json.dumps(SETTINGS,sort_keys=True).encode()).hexdigest()
