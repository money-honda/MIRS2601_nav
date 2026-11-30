import math

def planar_pose(transform):
    t, q = transform.translation, transform.rotation
    return {'x': t.x, 'y': t.y, 'a': math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))}

def project_scan(scan, pose):
    points = []
    for i in range(0, len(scan.ranges), 2):
        distance = scan.ranges[i]
        if not math.isfinite(distance) or not scan.range_min <= distance <= scan.range_max:
            continue
        angle = pose['a'] + scan.angle_min + i * scan.angle_increment
        points.append([pose['x'] + distance * math.cos(angle), pose['y'] + distance * math.sin(angle)])
    return points
