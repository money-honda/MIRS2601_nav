"""Circular body centred on base_link; radius comes from robot_shape_settings.json.

Coordinates are metres in base_link. Stop for an obstacle within 300 mm of
the body edge or 600 mm of the centre. LiDAR returns do not need classification.
"""
import math
from dataclasses import dataclass,asdict
import hashlib,json
from robot_shape_settings import SETTINGS as SHAPE_SETTINGS,load_settings


@dataclass(frozen=True)
class RobotGeometry:
    UNCERTAIN_OBJECT_MIN_RADIUS_M = .375
    EDGE_STOP_CLEARANCE_M = .30  # 2026-12-10 user: 30 cm all round (Pi 5 runtime had .125)

    shape: str = 'cylinder'
    width: float = .75
    length: float = .75
    cylinder_radius: float = .375
    front_limit: float = .50
    rear_limit: float = .50
    other_limit: float = .50
    margin: float = .03
    radial_reference_x: float = .005
    radial_reference_y: float = -.005

    @property
    def turn_radius(self):
        physical = math.hypot(self.width/2, self.length/2) if self.shape == 'square' else self.cylinder_radius
        return max(self.other_limit, physical+self.margin)

    @property
    def front_half_width(self):
        return (self.width/2 if self.shape == 'square' else self.cylinder_radius)+self.margin

    def inside_body(self, x, y, margin=0.):
        if self.shape == 'square':
            return abs(x) <= self.length/2+margin and abs(y) <= self.width/2+margin
        return math.hypot(x, y) <= self.cylinder_radius+margin

    def radial_distance(self, x, y):
        return math.hypot(x-self.radial_reference_x, y-self.radial_reference_y)

    def inside_stop_radius(self, x, y):
        distance = self.radial_distance(x, y)
        # Trigonometric projection can put an exact boundary hit a few ulps
        # beyond the boundary. This only absorbs floating-point roundoff.
        return distance <= self.other_limit or math.isclose(distance, self.other_limit, rel_tol=0., abs_tol=1e-12)


def obstacle_stop_radius(body_radius):
    # All returns may represent moving objects. Use the stricter of the two limits.
    return max(body_radius + RobotGeometry.EDGE_STOP_CLEARANCE_M, RobotGeometry.UNCERTAIN_OBJECT_MIN_RADIUS_M)


body_radius = SHAPE_SETTINGS.robot_radius_m
stop_radius = obstacle_stop_radius(body_radius)
GEOMETRY = RobotGeometry(
    width=2 * body_radius,
    length=2 * body_radius,
    cylinder_radius=body_radius,
    front_limit=stop_radius,
    rear_limit=stop_radius,
    other_limit=stop_radius,
    radial_reference_x=0.,
    radial_reference_y=0.,
)
GEOMETRY_SETTINGS_ID=hashlib.sha256(json.dumps(asdict(GEOMETRY),sort_keys=True).encode()).hexdigest()

def geometry_settings_current():
    try:return load_settings().robot_radius_m==GEOMETRY.cylinder_radius
    except (OSError,ValueError,TypeError):return False

def require_geometry_match(status):
    if not geometry_settings_current():
        raise ValueError('機体寸法が変更されています。停止後にreload-motionで再読込してください')
    if (status or {}).get('geometry_settings_id')!=GEOMETRY_SETTINGS_ID:
        raise ValueError('機体寸法が停止処理と一致しません。reload-motionで再読込してください')



def motion_clear(points, linear, angular, geometry=GEOMETRY):
    """Protect the configured stop circle and the future physical body.

    The cylinder's stop circle applies at rest, in reverse and while turning.
    Explicit square profiles retain their historical directional thresholds.
    Scan health is checked separately; an empty point list cannot prove safety.
    """
    for x, y in points:
        if geometry.inside_body(x, y, geometry.margin):
            return False, 'body_obstacle'
        if geometry.shape == 'cylinder':
            if geometry.inside_stop_radius(x, y):
                return False, 'near_obstacle'
        else:
            if math.hypot(x, y) <= geometry.other_limit:
                return False, 'near_obstacle'
            if linear > 1e-6 and 0 <= x <= geometry.front_limit and abs(y) <= geometry.front_half_width:
                return False, 'front_obstacle'
            if linear < -1e-6 and -geometry.rear_limit <= x <= 0 and abs(y) <= geometry.front_half_width:
                return False, 'rear_obstacle'
            if abs(angular) > 1e-6 and math.hypot(x, y) <= geometry.turn_radius:
                return False, 'rotation_obstacle'
        # The all-direction stop circle does not waive collision checks for the body as
        # it moves. A fast or curved approach can need more stopping space.
        if abs(linear) > 1e-6:
            for dt in (.2, .4, .6):
                a = angular*dt
                if abs(angular) < 1e-6:
                    px, py = linear*dt, 0.
                else:
                    px = linear/angular*math.sin(a)
                    py = linear/angular*(1-math.cos(a))
                rx, ry = x-px, y-py
                if geometry.inside_body(math.cos(a)*rx+math.sin(a)*ry,
                                        -math.sin(a)*rx+math.cos(a)*ry, geometry.margin):
                    return False, 'swept_obstacle'
    return True, 'clear'
