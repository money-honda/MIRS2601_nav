import json,os,signal,subprocess,time
from pathlib import Path
import rclpy
from std_msgs.msg import Float64MultiArray

root=Path('/home/mirs2601/mirs260x_migration')
rclpy.init()
node=rclpy.create_node('check_before_y_forward_restart')
diagnostics=[]
sub=node.create_subscription(Float64MultiArray,'/rc_debug',diagnostics.append,10)
start=time.monotonic()
while time.monotonic()-start<3:
    rclpy.spin_once(node,timeout_sec=.1)
if node.count_publishers('/cmd_vel') or not diagnostics or any(abs(m.data[i])>0 for m in diagnostics for i in (3,4,6,7,8,9)):
    raise RuntimeError('Cannot confirm zero motor outputs and no command source')
node.destroy_node()
rclpy.shutdown()

launch=json.loads((root/'logs/mapping-new-map-20261012-current.json').read_text())
launch_pid=launch['wrapper_pid']
launch_args=(Path('/proc')/str(launch_pid)/'cmdline').read_bytes().split(b'\0')
if str(root/'tools/mobile-mapping/mapping.launch.py').encode() not in launch_args:
    raise RuntimeError('Old launch identity mismatch')
odom_pids=[]
for p in Path('/proc').iterdir():
    if not p.name.isdigit():
        continue
    try:
        args=(p/'cmdline').read_bytes().split(b'\0')
        if args[0]==str(root/'install/mirs/lib/mirs/odometry_publisher').encode():
            odom_pids.append(int(p.name))
    except (FileNotFoundError,PermissionError,ProcessLookupError):
        pass
if len(odom_pids)!=1:
    raise RuntimeError('Unexpected odometry process count')
os.kill(launch_pid,signal.SIGINT)
os.kill(odom_pids[0],signal.SIGINT)
stop_start=time.monotonic()
while time.monotonic()-stop_start<12:
    remaining=[]
    for p in Path('/proc').iterdir():
        if not p.name.isdigit():
            continue
        try:
            args=(p/'cmdline').read_bytes().split(b'\0')
            if args and Path(args[0].decode()).name in ('odometry_publisher','async_slam_toolbox_node','static_transform_publisher'):
                remaining.append(int(p.name))
        except (FileNotFoundError,PermissionError,ProcessLookupError):
            pass
    if not remaining:
        break
    time.sleep(.3)
if remaining:
    raise RuntimeError('Old mapping processes remain: '+str(remaining))

command=['ros2','launch',str(root/'tools/mobile-mapping/mapping-y-forward.launch.py'),
         'laser_x:=0.005','laser_y:=-0.005','laser_z:=0.405','laser_yaw:=3.141592653589793']
log=root/('logs/mapping-y-forward-20261012-'+time.strftime('%H%M%S')+'.log')
with log.open('ab',buffering=0) as output:
    child=subprocess.Popen(command,cwd=root,stdin=subprocess.DEVNULL,stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
time.sleep(4)
report={'wrapper_pid':child.pid,'log':str(log),'command':command,'initial_yaw_rad':1.5707963267948966,
        'stopped_launch_pid':launch_pid,'stopped_odom_pids':odom_pids,'exit_code':child.poll(),
        'log_tail':log.read_text(errors='replace')[-3000:]}
(root/'logs/mapping-y-forward-20261012-current.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report),flush=True)
if child.poll() is not None:
    raise RuntimeError('New mapping launch exited')
