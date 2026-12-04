"""Preserve live mapping; cancel navigation and replace only changed nav/guard files."""
import datetime,hashlib,json,os,shutil,signal,subprocess,time,urllib.request
from pathlib import Path

ROOT=Path('/home/mirs2601/mirs260x_migration')
STAGE=ROOT/'updates/navigation-v3-20261015'
BASELINE={
    'front_obstacle_stop.py':'e586e1028de3eca03482b60f0e006b3b5db9725ee91634914a37ae584e146f92',
    'pin_nav_core.py':'f6d8a6bd2fb7535f4e1cf78767e13f705b6c55d2577d3016491ac2962c97b512',
    'pin_navigation.py':'28cb76968521f0a6b2023b6d7309d3fc3afb152a111f27f21e50533c60fb58c2',
    'navigation_policy.py':None,
}
NAMES=('navigation_policy.py','pin_nav_core.py','front_obstacle_stop.py','pin_navigation.py')


def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest() if path.exists() else None


def processes(name):
    found=[]
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit():continue
        try:
            args=(proc/'cmdline').read_bytes().decode().split('\0')
            env=(proc/'environ').read_bytes().split(b'\0')
        except (OSError,UnicodeError):continue
        if len(args)>1 and args[1]==str(ROOT/'tools'/name) and b'ROS_DOMAIN_ID=90' in env:
            found.append(int(proc.name))
    return found


def nav_status():
    with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=3) as response:return json.load(response)


def stop_exact(name,pid):
    if processes(name)!=[pid]:raise RuntimeError('Process changed before stop: '+name)
    os.kill(pid,signal.SIGINT)
    until=time.monotonic()+8
    while time.monotonic()<until:
        if not processes(name):return
        time.sleep(.1)
    raise RuntimeError('Process did not stop: '+name)


def observe_stationary(require_encoder_stable=True):
    import rclpy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Int32MultiArray,Float64MultiArray
    rclpy.init();node=rclpy.create_node('cruise_update_stationary_check')
    safe=[];diag=[];enc=[]
    node.create_subscription(Twist,'/cmd_vel_safe',lambda m:safe.append((m.linear.x,m.angular.z)),10)
    node.create_subscription(Float64MultiArray,'/rc_debug',lambda m:diag.append(list(m.data)),10)
    node.create_subscription(Int32MultiArray,'/encoder',lambda m:enc.append(list(m.data)),10)
    try:
        started=time.monotonic()
        while time.monotonic()-started<5:
            rclpy.spin_once(node,timeout_sec=.1)
            if node.count_publishers('/cmd_vel')!=0:raise RuntimeError('A motion publisher is active')
        if min(len(safe),len(diag),len(enc))<20:raise RuntimeError('Insufficient stationary telemetry')
        if any(not all(abs(v)<1e-6 for v in row) for row in safe):raise RuntimeError('Nonzero safe velocity')
        if any(len(row)<12 or any(abs(row[i])>1e-6 for i in (3,4,6,7,8,9)) for row in diag):
            raise RuntimeError('Motor diagnostics are not zero')
        if any(len(row)<2 for row in enc):raise RuntimeError('Incomplete encoder data')
        spread=[max(row[i] for row in enc)-min(row[i] for row in enc) for i in (0,1)]
        if max(spread)>20 and require_encoder_stable:
            raise RuntimeError('Encoder movement during update check: '+str(spread))
        return {'safe_samples':len(safe),'diag_samples':len(diag),'encoder_samples':len(enc),
                'encoder_spread':spread,'encoder_stable':max(spread)<=20,
                'raw_publishers':node.count_publishers('/cmd_vel')}
    finally:node.destroy_node();rclpy.shutdown()


def main():
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--motors-disconnected',action='store_true',
                        help='Only when the operator has confirmed physical motor battery removal')
    args=parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID')!='90':raise RuntimeError('Expected explicit hardware domain 90')
    manifest=json.loads((STAGE/'navigation-update-manifest.json').read_text())
    for name in NAMES:
        source=STAGE/name
        if digest(source)!=manifest['sha256'][name]:raise RuntimeError('Invalid payload: '+name)
        compile(source.read_bytes(),str(source),'exec')
        if digest(ROOT/'tools'/name)!=BASELINE[name]:raise RuntimeError('Unexpected current source: '+name)
    for name in ('robot_geometry.py','front_obstacle_logic.py','live_scan_safety.py','dynamic_map.py'):
        if digest(ROOT/'tools'/name)!=manifest['sha256'][name]:raise RuntimeError('Dependency changed: '+name)
    pids={name:processes(name) for name in ('pin_navigation.py','front_obstacle_stop.py')}
    if any(len(v)!=1 for v in pids.values()):raise RuntimeError('Unexpected runtime processes: '+str(pids))
    req=urllib.request.Request('http://127.0.0.1:8767/stop',data=b'{}',headers={'Content-Type':'application/json'})
    with urllib.request.urlopen(req,timeout=3) as response:assert json.load(response)['ok']
    until=time.monotonic()+4
    while time.monotonic()<until:
        if not nav_status().get('active'):break
        time.sleep(.1)
    else:raise RuntimeError('Navigation did not cancel')
    time.sleep(1.)
    # Counter noise must be resolved before driving, but need not prevent a
    # source-only update with motor power physically disconnected. Raw commands
    # and motor diagnostic output must still be zero in every case.
    stationary=observe_stationary(require_encoder_stable=not args.motors_disconnected)
    backup=ROOT/'backups'/('cruise-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f'))
    backup.mkdir(parents=True)
    for name in NAMES:
        if BASELINE[name] is not None:shutil.copy2(ROOT/'tools'/name,backup/name)
    (backup/'baseline.json').write_text(json.dumps(BASELINE,indent=2))
    stop_exact('pin_navigation.py',pids['pin_navigation.py'][0])
    stop_exact('front_obstacle_stop.py',pids['front_obstacle_stop.py'][0])
    changed=[]
    try:
        for name in NAMES:
            target=ROOT/'tools'/name;temporary=target.with_name(name+'.cruise-update-tmp')
            shutil.copy2(STAGE/name,temporary);os.chmod(temporary,0o644)
            os.replace(temporary,target);changed.append(name)
        subprocess.run(['bash',str(ROOT/'tools/mirs-command.sh'),'guard'],check=True,timeout=20)
        subprocess.run(['bash',str(ROOT/'tools/mirs-command.sh'),'nav'],check=True,timeout=20)
    except BaseException:
        # Ensure no new interpreter retains modules being rolled back.
        for name in ('pin_navigation.py','front_obstacle_stop.py'):
            running=processes(name)
            if len(running)==1:stop_exact(name,running[0])
            elif running:raise RuntimeError('Unexpected processes; manual recovery required')
        for name in reversed(changed):
            target=ROOT/'tools'/name
            if BASELINE[name] is None:target.unlink(missing_ok=True)
            else:shutil.copy2(backup/name,target)
        subprocess.run(['bash',str(ROOT/'tools/mirs-command.sh'),'guard'],check=True,timeout=20)
        subprocess.run(['bash',str(ROOT/'tools/mirs-command.sh'),'nav'],check=True,timeout=20)
        raise
    current=nav_status()
    if current.get('policy_version')!=3 or current.get('active') or current.get('state')!='idle':
        raise RuntimeError('Sources applied; idle policy 3 runtime was not confirmed: '+str(current))
    verified=observe_stationary(require_encoder_stable=not args.motors_disconnected)
    result={'backup':str(backup),'before':stationary,'after':verified,'navigation':nav_status(),
            'operator_confirmed_motor_battery_disconnected':args.motors_disconnected,
            'sha256':{name:digest(ROOT/'tools'/name) for name in NAMES},
            'processes':{name:processes(name) for name in ('pin_navigation.py','front_obstacle_stop.py')}}
    logfile=ROOT/'logs/cruise-update-20261016.json'
    logfile.write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print(json.dumps(result,ensure_ascii=False,indent=2),flush=True)


if __name__=='__main__':main()
