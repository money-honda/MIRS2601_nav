"""Motion compensation for the web overlay only; no ROS publishers or map writes.

The installed SLLIDAR driver sorts angles and reverses ranges (inverted=false).
Its positive time_increment therefore runs from the LAST array element to the
first. Keep that driver-specific order explicit; do not change /scan metadata or
the shared scan_projection used by navigation and obstacle handling.
"""
import math


def compose(parent, child):
    c, s = math.cos(parent['a']), math.sin(parent['a'])
    return {'x': parent['x'] + c * child['x'] - s * child['y'],
            'y': parent['y'] + s * child['x'] + c * child['y'],
            'a': parent['a'] + child['a']}


def interpolate(first, last, fraction):
    da = math.atan2(math.sin(last['a'] - first['a']), math.cos(last['a'] - first['a']))
    return {'x': first['x'] + fraction * (last['x'] - first['x']),
            'y': first['y'] + fraction * (last['y'] - first['y']),
            'a': first['a'] + fraction * da}


def scan_timing(scan):
    count = len(scan.ranges)
    dt = float(scan.time_increment)
    if not count or not math.isfinite(dt) or dt < 0:
        raise ValueError('Invalid scan timing')
    duration_ns = round((count - 1) * dt * 1e9)
    if duration_ns > 250_000_000:
        raise ValueError('Scan duration exceeds display compensation limit')
    stamp = scan.header.stamp
    start_ns = stamp.sec * 10**9 + stamp.nanosec
    return start_ns, start_ns + duration_ns


def project_motion_scan(scan, lookup, time_order='reverse'):
    """lookup(target, source, stamp_ns) returns an exact-time planar TF pose.

    Wait for TF through the scan END; never extrapolate or use a latest TF.
    Freeze map->odom at the end so a SLAM correction inside one revolution
    cannot bend the cloud. Interpolate odom->laser at <=10 ms intervals.
    Returned robot_pose and pose_stamp refer to the end of acquisition.
    """
    if time_order not in ('forward', 'reverse'):
        raise ValueError('Unknown scan time order')
    start_ns, end_ns = scan_timing(scan)
    duration_ns = end_ns - start_ns
    frame = scan.header.frame_id
    if duration_ns:
        map_odom = lookup('map', 'odom', end_ns)
        segments = max(1, math.ceil(duration_ns / 10_000_000))
        knots = [lookup('odom', frame, start_ns + round(duration_ns * i / segments))
                 for i in range(segments + 1)]
        robot = compose(map_odom, lookup('odom', 'base_link', end_ns))
    else:
        map_odom = {'x': 0., 'y': 0., 'a': 0.}
        segments = 1
        knots = [lookup('map', frame, start_ns)] * 2
        robot = lookup('map', 'base_link', start_ns)
    points = []
    count = len(scan.ranges)
    for i in range(0, count, 2):
        distance = scan.ranges[i]
        if not math.isfinite(distance) or not scan.range_min <= distance <= scan.range_max:
            continue
        fraction = ((count - 1 - i) if time_order == 'reverse' else i) / max(1, count - 1)
        position = fraction * segments if duration_ns else 0.
        index = min(segments - 1, int(position))
        laser = compose(map_odom, interpolate(knots[index], knots[index + 1], position - index))
        angle = laser['a'] + scan.angle_min + i * scan.angle_increment
        points.append([laser['x'] + distance * math.cos(angle),
                       laser['y'] + distance * math.sin(angle)])
    return {'header': {'frame_id': 'map',
                       'stamp': {'sec': scan.header.stamp.sec, 'nanosec': scan.header.stamp.nanosec}},
            'points': points, 'robot_pose': robot,
            'pose_stamp': {'sec': end_ns // 10**9, 'nanosec': end_ns % 10**9},
            'method': 'tf_motion_compensated' if duration_ns else 'tf_at_scan_timestamp',
            'scan_duration_s': duration_ns / 1e9, 'scan_time_order': time_order,
            'motion_compensation_source': 'odom_tf'}
