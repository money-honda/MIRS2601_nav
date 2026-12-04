import json,os,subprocess,time
from pathlib import Path

root=Path('/home/mirs2601/mirs260x_migration')
stage=os.environ['START_STAGE']
executables={'agent':'micro_ros_agent','odom':'odometry_publisher','mapping':'async_slam_toolbox_node'}
if stage not in executables:
    raise RuntimeError('Unknown stage')
for p in Path('/proc').iterdir():
    if not p.name.isdigit():
        continue
    try:
        args=(p/'cmdline').read_bytes().split(b'\0')
        if args and Path(args[0].decode()).name==executables[stage]:
            raise RuntimeError('Existing '+stage+' process: '+p.name)
        if stage=='mapping' and args and Path(args[0].decode()).name=='static_transform_publisher':
            raise RuntimeError('Existing static transform publisher; check for duplicate laser transform')
    except (FileNotFoundError,PermissionError,ProcessLookupError):
        pass
if stage=='agent':
    port='/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_44dcbf303dfbeb1193273ca4c6d924ec-if00-port0'
    if not Path(port).exists():
        raise RuntimeError('ESP32 not connected')
    command=['ros2','run','micro_ros_agent','micro_ros_agent','serial','--dev',port,'-v','4']
elif stage=='odom':
    command=['ros2','run','mirs','odometry_publisher','--ros-args','-p','wheel_radius:=0.04','-p','wheel_base:=0.397','-p','count_per_rev:=4096.0']
else:
    command=['ros2','launch',str(root/'tools/mobile-mapping/mapping.launch.py'),'laser_x:=0.005','laser_y:=-0.005','laser_z:=0.405','laser_yaw:=3.141592653589793']
log=root/('logs/'+stage+'-new-map-20261012-'+time.strftime('%H%M%S')+'.log')
with log.open('ab',buffering=0) as output:
    child=subprocess.Popen(command,cwd=root,stdin=subprocess.DEVNULL,stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
time.sleep(3)
report={'stage':stage,'wrapper_pid':child.pid,'command':command,'log':str(log),'exit_code':child.poll(),'log_tail':log.read_text(errors='replace')[-2200:]}
(root/('logs/'+stage+'-new-map-20261012-current.json')).write_text(json.dumps(report,indent=2))
print(json.dumps(report),flush=True)
if child.poll() is not None:
    raise RuntimeError(stage+' failed to start')
