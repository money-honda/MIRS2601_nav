"""One-time SLAM rate update; preserve the graph and never publish motion."""
import argparse
import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import re
import statistics
import sys
import time
import urllib.request


def patch_config(data):
    result = data
    for name, old, new in ((b'throttle_scans', b'10', b'1'),
                           (b'minimum_time_interval', b'1.0', b'0.1')):
        pattern = rb'(?m)^(\s*' + name + rb':\s*)' + re.escape(old) + rb'([ \t]*(?:#.*)?\r?)$'
        result, count = re.subn(pattern, lambda m: m[1] + new + m[2], result)
        if count != 1:
            raise RuntimeError('Expected exactly one old value: ' + name.decode())
    return result


def get_nav():
    with urllib.request.urlopen('http://127.0.0.1:8767/status', timeout=3) as response:
        value = json.load(response)
    if value.get('active') is not False:
        raise RuntimeError('Stop navigation before applying the SLAM settings')
    return value


def atomic_write(path, data):
    temp = path.with_name('.' + path.name + '.rate-update.tmp')
    try:
        with temp.open('xb') as output:
            output.write(data)
            output.flush()
            os.fsync(output.fileno())
        os.chmod(temp, path.stat().st_mode & 0o777)
        temp.replace(path)
    finally:
        if temp.exists():
            temp.unlink()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--apply', action='store_true', help='Apply and verify the two rate settings')
    parser.add_argument('--root', default='/home/mirs2601/mirs260x_migration')
    args = parser.parse_args()
    root = Path(args.root).resolve()
    config = root / 'tools/mobile-mapping/params-lidar-pose-20261013.yaml'
    original = config.read_bytes()
    updated = patch_config(original)
    if not args.apply:
        print('CHECK_OK: throttle_scans 10 -> 1; minimum_time_interval 1.0 -> 0.1')
        return
    import fcntl
    sys.path.insert(0, str(root / 'tools'))
    from mirs_command import save, start, processes
    from reset_map import wait_idle
    from live_view_recovery import owns, stop_owned
    import rclpy
    from lifecycle_msgs.msg import Transition, State
    from lifecycle_msgs.srv import ChangeState, GetState
    from rcl_interfaces.srv import SetParameters, DescribeParameters, GetParameters
    from rclpy.parameter import Parameter
    from slam_toolbox.srv import DeserializePoseGraph
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
    from sensor_msgs.msg import LaserScan
    from rclpy.qos import qos_profile_sensor_data

    def current_map_pose():
        # A newly started, idle navigator has no cached pose until preview/start.
        # Read the actual SLAM pose instead of requiring that optional UI cache.
        rclpy.init()
        reader = rclpy.create_node('slam_rate_pose_snapshot')
        received = []
        subscription = reader.create_subscription(PoseWithCovarianceStamped, '/pose',
                                                  received.append, qos_profile_sensor_data)
        try:
            deadline = time.monotonic() + 8
            while time.monotonic() < deadline:
                rclpy.spin_once(reader, timeout_sec=.1)
                if not received:
                    continue
                msg = received[-1]
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                p = msg.pose.pose
                q = p.orientation
                pose = {'x': p.position.x, 'y': p.position.y,
                        'a': math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))}
                if -.1 <= time.time()-stamp <= .5 and all(math.isfinite(v) for v in pose.values()):
                    return pose
            raise RuntimeError('No fresh finite SLAM pose')
        finally:
            reader.destroy_subscription(subscription)
            reader.destroy_node()
            rclpy.shutdown()

    stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    backup = root / 'backups' / ('before-slam-rate-' + stamp)
    report = {'backup': str(backup), 'changed': False, 'navigation_paused': False}
    with (root / 'logs/mirs-command.lock').open('a') as lock:
        deadline = time.monotonic() + 55
        while True:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except BlockingIOError:
                if time.monotonic() >= deadline:
                    raise RuntimeError('Another MIRS command is running')
                time.sleep(.2)
        before = get_nav()
        before['pose'] = current_map_pose()
        report['stationary'] = wait_idle()
        backup.mkdir(parents=True, exist_ok=False)
        (backup / config.name).write_bytes(original)
        (backup / 'navigation-before.json').write_text(json.dumps(before, ensure_ascii=False, indent=2))
        old_graphs = set((root / 'maps').glob('mobile-*/saved-*.posegraph'))
        print('SAVING_MAP', flush=True)
        save()
        graphs = set((root / 'maps').glob('mobile-*/saved-*.posegraph')) - old_graphs
        if len(graphs) != 1:
            raise RuntimeError('Cannot identify the graph backup')
        graph = next(iter(graphs)).with_suffix('')
        if any(not graph.with_suffix(ext).is_file() or graph.with_suffix(ext).stat().st_size == 0
               for ext in ('.posegraph', '.data', '.yaml')):
            raise RuntimeError('Incomplete map backup; leaving running SLAM unchanged')
        report['saved_graph'] = str(graph)
        before = get_nav()
        before['pose'] = current_map_pose()
        report['restore_pose'] = before['pose']
        if config.read_bytes() != original:
            raise RuntimeError('Configuration changed during backup')
        nav_ids = processes('pin_navigation.py')
        if len(nav_ids) != 1 or not owns(nav_ids[0], root / 'tools/pin_navigation.py', True):
            raise RuntimeError('Cannot identify the project navigation process')
        rclpy.init()
        node = rclpy.create_node('slam_rate_update')
        clients = {}

        def call(cls, suffix, request, timeout=15):
            key = (cls, suffix)
            if key not in clients:
                clients[key] = node.create_client(cls, '/slam_toolbox/' + suffix)
            client = clients[key]
            if not client.wait_for_service(timeout_sec=5):
                raise RuntimeError('Service unavailable: ' + suffix)
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
            if not future.done() or future.exception() or future.result() is None:
                raise RuntimeError('Service failed: ' + suffix)
            return future.result()

        def state():
            return call(GetState, 'get_state', GetState.Request()).current_state.id

        def transition(which):
            request = ChangeState.Request()
            request.transition.id = which
            if not call(ChangeState, 'change_state', request).success:
                raise RuntimeError('SLAM lifecycle transition rejected: ' + str(which))

        def configure_rate(throttle, minimum):
            current = state()
            if current == State.PRIMARY_STATE_ACTIVE:
                transition(Transition.TRANSITION_DEACTIVATE)
                current = state()
            if current == State.PRIMARY_STATE_INACTIVE:
                transition(Transition.TRANSITION_CLEANUP)
            if state() != State.PRIMARY_STATE_UNCONFIGURED:
                raise RuntimeError('SLAM did not reach unconfigured state')
            request = SetParameters.Request()
            request.parameters = [Parameter('throttle_scans', value=throttle).to_parameter_msg(),
                                  Parameter('minimum_time_interval', value=minimum).to_parameter_msg()]
            response = call(SetParameters, 'set_parameters', request)
            if len(response.results) != 2 or not all(r.successful for r in response.results):
                raise RuntimeError('SLAM parameter update rejected: ' + str(response.results))
            transition(Transition.TRANSITION_CONFIGURE)
            transition(Transition.TRANSITION_ACTIVATE)
            request = DeserializePoseGraph.Request()
            request.filename = str(graph)
            request.match_type = request.START_AT_GIVEN_POSE
            request.initial_pose.x = before['pose']['x']
            request.initial_pose.y = before['pose']['y']
            request.initial_pose.theta = before['pose']['a']
            call(DeserializePoseGraph, 'deserialize_map', request, timeout=30)
            if state() != State.PRIMARY_STATE_ACTIVE:
                raise RuntimeError('SLAM is not active after map restoration')

        def verify_rates(duration=10):
            stamps = {'scan': [], 'pose': []}
            ages = {}
            safe_count = [0]
            bad_output = [False]
            poses = []
            slam_ids = processes('async_slam_toolbox_node')
            def cpu_ticks():
                if len(slam_ids) != 1:
                    return None
                fields = (Path('/proc') / str(slam_ids[0]) / 'stat').read_text().split(') ', 1)[1].split()
                return int(fields[11]) + int(fields[12])
            cpu_before = cpu_ticks()
            def measurement(kind, message):
                value = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
                stamps[kind].append(value)
                ages[kind] = time.time() - value
                if kind == 'pose':
                    pose = message.pose.pose
                    q = pose.orientation
                    poses.append({'x': pose.position.x, 'y': pose.position.y,
                                  'a': math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))})
            def safe(message):
                safe_count[0] += 1
                if any(not math.isfinite(x) or abs(x) > 1e-9 for x in (message.linear.x, message.angular.z)):
                    bad_output[0] = True
            subscriptions = [node.create_subscription(LaserScan, '/scan', lambda m: measurement('scan', m), qos_profile_sensor_data),
                             node.create_subscription(PoseWithCovarianceStamped, '/pose', lambda m: measurement('pose', m), qos_profile_sensor_data),
                             node.create_subscription(Twist, '/cmd_vel_safe', safe, 10)]
            start_at = time.monotonic()
            while time.monotonic() - start_at < duration:
                rclpy.spin_once(node, timeout_sec=.05)
            intervals = {kind: [b-a for a, b in zip(values, values[1:]) if b > a]
                         for kind, values in stamps.items()}
            metrics = {'duration_s': time.monotonic() - start_at,
                       'counts': {k: len(v) for k, v in stamps.items()}, 'latest_age_s': ages,
                       'median_interval_s': {k: statistics.median(v) if v else None for k, v in intervals.items()},
                       'max_interval_s': {k: max(v) if v else None for k, v in intervals.items()},
                       'safe_messages': safe_count[0], 'nonzero_safe_output': bad_output[0],
                       'raw_command_publishers': node.count_publishers('/cmd_vel')}
            cpu_after = cpu_ticks()
            metrics['slam_cpu_percent_one_core'] = (100*(cpu_after-cpu_before)/os.sysconf('SC_CLK_TCK')/metrics['duration_s']
                                                    if cpu_before is not None and cpu_after is not None else None)
            metrics['cpu_cores'] = os.cpu_count()
            metrics['system_load_1m'] = os.getloadavg()[0]
            metrics['last_pose'] = poses[-1] if poses else None
            if poses:
                old = before['pose']
                metrics['restored_position_difference_m'] = math.hypot(poses[-1]['x']-old['x'], poses[-1]['y']-old['y'])
                da = poses[-1]['a']-old['a']
                metrics['restored_heading_difference_rad'] = abs(math.atan2(math.sin(da), math.cos(da)))
            for subscription in subscriptions:
                node.destroy_subscription(subscription)
            return metrics

        try:
            if state() != State.PRIMARY_STATE_ACTIVE:
                raise RuntimeError('SLAM is not active before update')
            request = DescribeParameters.Request()
            request.names = ['throttle_scans', 'minimum_time_interval']
            if any(d.read_only for d in call(DescribeParameters, 'describe_parameters', request).descriptors):
                raise RuntimeError('Rate parameters are read-only')
            stop_owned(nav_ids[0], root / 'tools/pin_navigation.py', True)
            report['navigation_paused'] = True
            atomic_write(config, updated)
            report['changed'] = True
            print('APPLYING_RATE_AND_RESTORING_GRAPH', flush=True)
            configure_rate(1, .1)
            report['verification'] = verify_rates()
            metrics = report['verification']
            if (metrics['counts']['pose'] < 20 or metrics['counts']['scan'] < 40
                    or (metrics['median_interval_s']['pose'] or 99) > .4
                    or ages_unhealthy(metrics['latest_age_s']) or metrics['safe_messages'] < 40
                    or metrics['nonzero_safe_output'] or metrics['raw_command_publishers'] != 0
                    or metrics.get('restored_position_difference_m', 99) > .25
                    or metrics.get('restored_heading_difference_rad', 99) > .25):
                raise RuntimeError('Updated SLAM frequency or stop verification did not pass')
            request = GetParameters.Request()
            request.names = ['throttle_scans', 'minimum_time_interval']
            values = call(GetParameters, 'get_parameters', request).values
            report['live_parameters'] = {'throttle_scans': values[0].integer_value,
                                         'minimum_time_interval': values[1].double_value}
            start('nav')
            report['navigation_paused'] = False
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                try:
                    nav_after = get_nav()
                    if nav_after.get('guard_fresh') and nav_after.get('motion_settings_match'):
                        report['navigation_after'] = nav_after
                        break
                except OSError:
                    pass
                time.sleep(.2)
            else:
                raise RuntimeError('Navigation restart readiness check timed out')
            report['config_sha256'] = hashlib.sha256(config.read_bytes()).hexdigest()
            report['success'] = True
        except Exception as error:
            report['error'] = str(error)
            if report['changed']:
                try:
                    if config.read_bytes() != updated:
                        raise RuntimeError('Concurrent config change; rollback cannot overwrite it')
                    atomic_write(config, original)
                    configure_rate(10, 1.0)
                    report['rollback'] = 'Original rate and saved map restored'
                    if not processes('pin_navigation.py'):
                        start('nav')
                    report['navigation_paused'] = False
                except Exception as rollback_error:
                    report['rollback_error'] = str(rollback_error)
            elif report['navigation_paused']:
                start('nav')
                report['navigation_paused'] = False
            raise
        finally:
            (backup / 'result.json').write_text(json.dumps(report, ensure_ascii=False, indent=2))
            print('RESULT', json.dumps(report, ensure_ascii=False), flush=True)
            node.destroy_node()
            rclpy.shutdown()


def ages_unhealthy(ages):
    return any(not math.isfinite(ages.get(k, float('inf'))) or not -.1 <= ages.get(k, 99) <= .5
               for k in ('scan', 'pose'))


if __name__ == '__main__':
    main()
