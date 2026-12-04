"""Deterministic camera/laser fixtures, not a real detector or calibration."""
import math
from person_target import CameraTarget


def camera_packet(now, config, person=(2., 0.), pose=(0., 0., 0.), person_id='7', seq=None, **changes):
    dx, dy = person[0]-pose[0], person[1]-pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    bx, by = c*dx+s*dy, -s*dx+c*dy
    bearing = math.atan2(by-config.camera_y_m, bx-config.camera_x_m)-math.radians(config.camera_yaw_deg)
    u = config.cx_px-config.fx_px*math.tan(bearing)
    data = dict(version=1, source='synthetic-camera', seq=round(now*1000) if seq is None else seq,
                stamp=now, identity_stamp=now, detected=True, identity_confirmed=True,
                person_id=person_id, bbox=[u-20., 80., 40., 50.], image_width=config.image_width,
                image_height=config.image_height, frame_id=config.frame_id, head_yaw_deg=0., head_pitch_deg=0.)
    data.update(changes)
    return data


def laser_ranges(people=((2., 0.),), pose=(0., 0., 0.), extra_circles=(), count=1080):
    circles = [(x, y+side, .07) for x, y in people for side in (-.18, .18)]+list(extra_circles)
    result = []
    for i in range(count):
        angle = -math.pi+i*2*math.pi/count+pose[2]
        dx, dy = math.cos(angle), math.sin(angle)
        wall = []
        if abs(dx) > 1e-9: wall.append(((10. if dx > 0 else -10.)-pose[0])/dx)
        if abs(dy) > 1e-9: wall.append(((10. if dy > 0 else -10.)-pose[1])/dy)
        distance = min(d for d in wall if d > 0.)
        for x, y, radius in circles:
            ox, oy = x-pose[0], y-pose[1]
            along = ox*dx+oy*dy
            discriminant = radius**2-(ox**2+oy**2-along**2)
            if along > 0 and discriminant >= 0:
                near = along-math.sqrt(discriminant)
                if near > 0: distance = min(distance, near)
        result.append(distance)
    return result
