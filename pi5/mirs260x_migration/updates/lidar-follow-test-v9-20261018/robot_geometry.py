"""Distances are metres from base_link/LiDAR centre, not from the bumper.

Keep square geometry until the physical conversion to a cylinder is complete.
"""
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class RobotGeometry:
    shape: str = 'square'
    width: float = .50
    length: float = .50
    cylinder_radius: float = .25
    front_limit: float = .50
    rear_limit: float = .50
    other_limit: float = .30
    margin: float = .03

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


GEOMETRY = RobotGeometry()


def motion_clear(points, linear, angular, geometry=GEOMETRY):
    """Permit turning away from a front return, but protect the swept corners.

    Raw finite returns only. Scan health is checked separately, so absence of
    returns here never by itself authorizes motion.
    """
    for x, y in points:
        if geometry.inside_body(x, y, geometry.margin):
            return False, 'body_obstacle'
        if math.hypot(x, y) <= geometry.other_limit:
            return False, 'near_obstacle'
        if linear > 1e-6 and 0 <= x <= geometry.front_limit and abs(y) <= geometry.front_half_width:
            return False, 'front_obstacle'
        if linear < -1e-6 and -geometry.rear_limit <= x <= 0 and abs(y) <= geometry.front_half_width:
            return False, 'rear_obstacle'
        if abs(angular) > 1e-6 and math.hypot(x, y) <= geometry.turn_radius:
            return False, 'rotation_obstacle'
        # Check a short swept footprint as well as directional thresholds.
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
