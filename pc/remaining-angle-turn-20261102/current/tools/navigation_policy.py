"""Shared navigation limits, in metres and seconds; no ROS dependencies."""
import math
from robot_geometry import GEOMETRY
from encoder_runtime import USE_ENCODERS,MOTOR_CONTROL
from motion_settings import (OBSTACLE_STOP_ENABLED,MIN_LINEAR_SPEED,MAX_LINEAR_SPEED,MAX_ANGULAR_SPEED,
                             MIN_TURN_ANGULAR_SPEED,TURN_IN_PLACE_THRESHOLD_RAD,HEADING_TOLERANCE_RAD,MOTION_SETTINGS_ID)

POLICY_VERSION = 17
REVERSE_ENABLED = False
CAUTIOUS_SPEED = MIN_LINEAR_SPEED
AVOID_DISTANCE = 2.0
ACCELERATION = .10
REVERSE_SPEED = MIN_LINEAR_SPEED
REVERSE_DISTANCE = .50
# Goal distance is measured from the current position, not the map origin.
# Keep the existing ON-mode bounds; OFF allows a direct goal up to 20 m.
OFF_MAX_GOAL_DISTANCE = 20.0
MAX_GOAL_DISTANCE = (25.0 if USE_ENCODERS else 1.0) if OBSTACLE_STOP_ENABLED else OFF_MAX_GOAL_DISTANCE
MAX_PATH_LENGTH = max(75.0 if USE_ENCODERS else 5.0, MAX_GOAL_DISTANCE)
STALL_TIMEOUT = 120.0 if USE_ENCODERS else 8.0
# OFF/open-loop needs enough time for the longer direct route, including
# turning and acceleration. Freshness, heartbeat and stall checks still apply.
MAX_GOAL_TIME = (1200.0 if USE_ENCODERS else
                 20.0 if OBSTACLE_STOP_ENABLED else
                 max(20.0, 2.0 * OFF_MAX_GOAL_DISTANCE / MIN_LINEAR_SPEED + 30.0))


def route_obstacle(points, heading=0., distance=AVOID_DISTANCE, half_width=None):
    """Look along the intended departure, not at every wall around the robot.

    Distance is from the central LiDAR. Only hits before the target matter.
    The width protects the square's swept corners and grid rounding.
    """
    if not OBSTACLE_STOP_ENABLED:return False
    if half_width is None:half_width=GEOMETRY.turn_radius+.04
    c,s=math.cos(heading),math.sin(heading)
    return any(0 < c*x+s*y <= distance and abs(-s*x+c*y) <= half_width
               for x,y in points)


def cruise_clear(live):
    """Require observed surrounding space and a two-metre forward corridor.

    Missing rays and unknown map cells cannot authorize extra speed. Existing
    bounded interpolation in observed() still applies; raw hits always win.
    """
    if not live.healthy:return False
    if any(math.hypot(x,y)<=.65 for x,y in live.points):return False
    if route_obstacle(live.points):return False
    width=GEOMETRY.turn_radius+.04
    for i in range(18):
        x=.3+1.7*i/17
        if not all(live.observed(x,y) for y in (-width,0.,width)):return False
    for i in range(25):
        angle=2*math.pi*i/24
        if not live.observed(.65*math.cos(angle),.65*math.sin(angle)):return False
    return True


def speed_limit(live, heading_error, angular, waypoint_distance, goal_distance):
    if (abs(heading_error)<.04 and abs(angular)<.04 and
            waypoint_distance>.3 and goal_distance>.3 and
            (not OBSTACLE_STOP_ENABLED or cruise_clear(live))):
        return MAX_LINEAR_SPEED
    return CAUTIOUS_SPEED


def ramp_speed(target, previous, dt):
    """Gradual acceleration; any requested stop/deceleration is immediate."""
    if target*previous<0:return 0.
    magnitude=min(abs(target),abs(previous)+ACCELERATION*max(0.,min(dt,.15)))
    return math.copysign(magnitude,target)


def guarded_linear(requested, angular, live):
    """Independent output ceiling, including commands from other publishers."""
    limit=(MAX_LINEAR_SPEED if requested>0 and abs(angular)<.04 and
           (not OBSTACLE_STOP_ENABLED or live is not None and cruise_clear(live)) else CAUTIOUS_SPEED)
    if not REVERSE_ENABLED:return max(0.,min(limit,requested))
    return max(-min(REVERSE_SPEED,limit),min(limit,requested))
