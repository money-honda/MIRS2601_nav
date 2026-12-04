import json, subprocess, time
from pathlib import Path
root = Path('/home/mirs2601/mirs260x_migration')
ports = {'lidar': '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_467ff0fae9766644a3df8de4a4e8cc7b-if00-port0', 'agent': '/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_44dcbf303dfbeb1193273ca4c6d924ec-if00-port0'}
commands = {'lidar': ['ros2', 'run', 'sllidar_ros2', 'sllidar_node', '--ros-args', '-p', 'serial_port:='+ports['lidar'], '-p', 'serial_baudrate:=256000', '-p', 'frame_id:=laser', '-p', 'inverted:=false', '-p', 'angle_compensate:=true'], 'agent': ['ros2', 'run', 'micro_ros_agent', 'micro_ros_agent', 'serial', '--dev', ports['agent'], '-v', '4']}
existing = []
for proc in Path('/proc').iterdir():
    if proc.name.isdigit():
        try:
            args = [x.decode() for x in (proc/'cmdline').read_bytes().split(b'\0') if x]
            if args and Path(args[0]).name in ('sllidar_node', 'micro_ros_agent'):
                existing.append(args)
        except OSError:
            pass
if existing:
    raise RuntimeError('Existing hardware processes; do not start duplicates: '+repr(existing))
for stage, command in commands.items():
    if not Path(ports[stage]).exists():
        raise RuntimeError(stage+' USB device missing')
    log = root / ('logs/'+stage+'-20261013-'+time.strftime('%H%M%S')+'.log')
    with log.open('ab', buffering=0) as output:
        child = subprocess.Popen(command, cwd=root, stdin=subprocess.DEVNULL, stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
    time.sleep(3)
    report = {'stage':stage, 'pid':child.pid, 'log':str(log), 'command':command, 'exit_code':child.poll(), 'tail':log.read_text(errors='replace')[-1800:]}
    (root/('logs/'+stage+'-20261013-current.json')).write_text(json.dumps(report, indent=2))
    print(json.dumps(report), flush=True)
    if child.poll() is not None:
        raise RuntimeError(stage+' startup failed')
