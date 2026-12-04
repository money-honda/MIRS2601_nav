import json, subprocess, time
from pathlib import Path
root = Path('/home/mirs2601/mirs260x_migration')
for proc in Path('/proc').iterdir():
    if not proc.name.isdigit():
        continue
    try:
        args = (proc/'cmdline').read_bytes().split(b'\0')
        if args and Path(args[0].decode()).name in ('odometry_publisher', 'async_slam_toolbox_node', 'static_transform_publisher'):
            raise RuntimeError('Mapping/TF already running: '+proc.name)
    except (FileNotFoundError, PermissionError):
        pass
command = ['ros2', 'launch', str(root/'tools/mobile-mapping/mapping-y-forward.launch.py'), 'laser_x:=0.005', 'laser_y:=-0.005', 'laser_z:=0.405', 'laser_yaw:=3.141592653589793']
(root/'maps/mobile-20261013-y-forward').mkdir(parents=True,exist_ok=True)
log = root / ('logs/mapping-y-forward-20261013-'+time.strftime('%H%M%S')+'.log')
with log.open('ab',buffering=0) as output:
    child = subprocess.Popen(command,cwd=root,stdin=subprocess.DEVNULL,stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
time.sleep(4)
report = {'pid':child.pid,'log':str(log),'command':command,'exit_code':child.poll(),'tail':log.read_text(errors='replace')[-2200:]}
(root/'logs/mapping-y-forward-20261013-current.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report),flush=True)
if child.poll() is not None:
    raise RuntimeError('Mapping startup failed')
