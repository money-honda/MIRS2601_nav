"""Convenience commands for sensing and mapping. Does not publish motor commands."""
import argparse, datetime, fcntl, os, subprocess, time
from pathlib import Path

ROOT=Path(__file__).resolve().parent.parent
SERIAL=Path('/dev/serial/by-id')
PORTS={
 'lidar':'usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_467ff0fae9766644a3df8de4a4e8cc7b-if00-port0',
 'agent':'usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_44dcbf303dfbeb1193273ca4c6d924ec-if00-port0',
}
from remote_sensing import REMOTE
EXECUTABLES={'lidar':'sllidar_node','filter':'scan_self_filter.py','agent':'micro_ros_agent','map':'async_slam_toolbox_node','guard':'front_obstacle_stop.py','nav':'pin_navigation.py','odom':'odometry_publisher'}

def processes(executable):
    found=[]
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit(): continue
        try:
            args=(proc/'cmdline').read_bytes().split(b'\0')
            if args and (Path(os.fsdecode(args[0])).name==executable or (executable.endswith('.py') and len(args)>1 and Path(os.fsdecode(args[1])).name==executable)):
                if executable.endswith('.py'):
                    entries=(proc/'environ').read_bytes().split(b'\0')
                    expected=('ROS_DOMAIN_ID='+os.environ.get('ROS_DOMAIN_ID','90')).encode()
                    if expected not in entries: continue
                found.append(int(proc.name))
        except (OSError,ValueError): pass
    return found

def start(kind):
    if REMOTE and kind in ('lidar','filter','map'):
        raise RuntimeError(f'{kind} はJetsonで動かしています(jetson/README.md)')
    from self_filter_model import active_model
    # Mapping reuses the running LiDAR and does not configure the scan filter.
    filtering=kind!='map' and active_model() is not None
    existing=processes(EXECUTABLES[kind])
    if kind=='lidar' and len(existing)==1:
        from live_view_recovery import repair_deleted_driver
        if repair_deleted_driver(ROOT,existing[0],SERIAL/PORTS['lidar']):existing=[]
    if existing:
        if len(existing)>1: raise RuntimeError(f'Multiple {kind} processes: {existing}')
        if kind=='lidar' and filtering:
            args=(Path('/proc')/str(existing[0])/'cmdline').read_bytes().split(b'\0')
            if b'/scan:=/scan_raw' not in args:
                raise RuntimeError('Existing LiDAR bypasses self-filter; stop it before restarting with make lidar')
            start('filter')
        print(f'{kind}: already running, PID {existing[0]}',flush=True)
        return
    if kind in PORTS:
        port=SERIAL/PORTS[kind]
        if not port.exists(): raise RuntimeError(f'{kind} USB device missing: {port}')
    if kind=='filter':
        if not filtering:
            print('filter: disabled by profile',flush=True); return
        command=['python3',str(ROOT/'tools/scan_self_filter.py')]
    elif kind=='nav':
        command=['python3',str(ROOT/'tools/pin_navigation.py')]
    elif kind=='odom':  # on the Pi 5 next to the ESP32 agent; mapping-y-forward.launch.py starts it when sensing is local
        command=['ros2','run','mirs','odometry_publisher','--ros-args','-r','__node:=odometry_publisher',
                 '-p','wheel_radius:=0.04','-p','wheel_base:=0.397','-p','count_per_rev:=4096.0','-p','initial_yaw:=1.5707963267948966']
    elif kind=='guard':
        command=['python3',str(ROOT/'tools/front_obstacle_stop.py')]
    elif kind=='lidar':
        command=['ros2','run','sllidar_ros2','sllidar_node','--ros-args',
                 '-p',f'serial_port:={port}','-p','serial_baudrate:=256000',
                 '-p','frame_id:=laser','-p','inverted:=false','-p','angle_compensate:=true']
        if filtering: command += ['-r','/scan:=/scan_raw']
    elif kind=='agent':
        command=['ros2','run','micro_ros_agent','micro_ros_agent','serial','--dev',str(port),'-v','4']
    else:
        if processes('odometry_publisher') or processes('lidar_reference_frame.py') or processes('static_transform_publisher'):
            raise RuntimeError('Partial mapping/TF process is running; inspect make status before starting a new map')
        if not processes(EXECUTABLES['lidar']) or not processes(EXECUTABLES['agent']):
            raise RuntimeError('Start LiDAR and ESP32 agent first: make up')
        command=['ros2','launch',str(ROOT/'tools/mobile-mapping/mapping-y-forward.launch.py'),
                 'laser_x:=0.005','laser_y:=-0.005','laser_z:=0.405','laser_yaw:=3.141592653589793']
    stamp=datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    log=ROOT/'logs'/f'{kind}-make-{stamp}.log'
    log.parent.mkdir(exist_ok=True)
    with log.open('wb') as output:
        child=subprocess.Popen(command,cwd=ROOT,stdin=subprocess.DEVNULL,stdout=output,
                               stderr=subprocess.STDOUT,start_new_session=True)
    time.sleep(3)
    if child.poll() is not None:
        raise RuntimeError(f'{kind} startup failed. See {log}')
    print(f'{kind}: started, launcher PID {child.pid}; log {log}',flush=True)
    if kind=='lidar' and filtering: start('filter')

def save():
    import rclpy
    from slam_toolbox.srv import SerializePoseGraph
    folder=ROOT/'maps'/('mobile-'+datetime.date.today().strftime('%Y%m%d'))
    folder.mkdir(parents=True,exist_ok=True)
    base=str(folder/('saved-'+datetime.datetime.now().strftime('%H%M%S-%f')))
    subprocess.run(['ros2','run','nav2_map_server','map_saver_cli','-f',base,
                    '--ros-args','-r','map:=/map_dynamic','-p','save_map_timeout:=10.0'],check=True,timeout=30)
    rclpy.init(); node=rclpy.create_node('mirs_make_save')
    try:
        client=node.create_client(SerializePoseGraph,'/slam_toolbox/serialize_map')
        if not client.wait_for_service(timeout_sec=5): raise RuntimeError('Graph save service unavailable')
        request=SerializePoseGraph.Request(); request.filename=base
        future=client.call_async(request)
        rclpy.spin_until_future_complete(node,future,timeout_sec=20)
        if not future.done() or future.exception() or future.result().result!=0:
            raise RuntimeError('Graph save failed; map image may already be saved')
        print('Saved map and graph: '+base)
    finally:
        node.destroy_node(); rclpy.shutdown()

def main():
    parser=argparse.ArgumentParser(); parser.add_argument('command',choices=['up','lidar','filter','agent','map','guard','status','save','release','nav','reset-map','recover-view','reload-motion','prepare-view','view-session'])
    args=parser.parse_args()
    (ROOT/'logs').mkdir(exist_ok=True)
    if args.command=='view-session':
        from view_startup import run_view_session
        run_view_session(ROOT)
        return
    with (ROOT/'logs/mirs-command.lock').open('a') as lock:
        deadline=time.monotonic()+55
        while True:
            try:
                fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
                break
            except BlockingIOError:
                if time.monotonic()>=deadline:
                    raise RuntimeError('Another command is still running; retry after it finishes')
                time.sleep(.2)
        if args.command=='status':
            for kind,exe in EXECUTABLES.items():
                if not(REMOTE and kind in('lidar','map')): print(f'{kind}: {processes(exe) or "stopped"}')
            if REMOTE: print('lidar/map/camera: Jetson')
            for exe in ['odometry_publisher','lidar_reference_frame.py','static_transform_publisher']: print(f'{exe}: {processes(exe) or "stopped"}')
        elif args.command in ('prepare-view','up'):
            from view_startup import prepare_view
            try:prepare_view(ROOT,start,processes,SERIAL/PORTS['lidar'])
            except (RuntimeError,subprocess.CalledProcessError) as error:raise SystemExit('表示の準備を完了できません: '+str(error))
        elif args.command=='reload-motion':
            from reload_motion import reload_motion
            reload_motion(ROOT,start,processes)
        elif args.command=='recover-view':
            from live_view_recovery import recover_view
            try:recover_view(ROOT,start,processes,SERIAL/PORTS['lidar'])
            except (RuntimeError,subprocess.CalledProcessError) as error:raise SystemExit('表示の復旧を完了できません: '+str(error))
        elif args.command=='save': save()
        elif args.command=='reset-map':
            from reset_map import reset_map
            reset_map(ROOT,save,start)
        elif args.command=='release':
            subprocess.run(['ros2','service','call','/front_stop/reset','std_srvs/srv/Trigger','{}'],check=True,timeout=10)
        else:
            if args.command=='agent': start('guard')
            start(args.command)

if __name__=='__main__': main()
