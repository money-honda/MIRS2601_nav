import os, signal, subprocess, time, json
from pathlib import Path
import yaml

root = Path('/home/mirs2601/mirs260x_migration')
original = root/'tools/mobile-mapping/params-precise-20261011.yaml'
config = yaml.safe_load(original.read_text())
p = config['slam_toolbox']['ros__parameters']
p.update(minimum_travel_distance=0.0, minimum_travel_heading=0.0,
         minimum_time_interval=1.0, throttle_scans=10, map_update_interval=2.0)
base = root/'tools/mobile-mapping/params-lidar-pose-20261013.yaml'
if base.exists():
    raise RuntimeError('Configuration already exists; inspect before repeating')
base.write_text(yaml.safe_dump(config))
p.update(map_file_name=str(root/'maps/mobile-20261013-y-forward/before_rotation_pose_fix'),
         map_start_pose=[0.020991355642053067,3.249696448913675,1.4286372201921278])
recovery=root/'tools/mobile-mapping/params-lidar-pose-recovery-20261013.yaml'
recovery.write_text(yaml.safe_dump(config))
cmd=Path('/proc/3753/cmdline').read_bytes().replace(b'\0',b' ').decode()
if '/slam_toolbox/async_slam_toolbox_node' not in cmd or str(original) not in cmd:
    raise RuntimeError('Unexpected SLAM process; refusing to stop')
os.kill(3753,signal.SIGINT)
for _ in range(50):
    if not Path('/proc/3753').exists(): break
    time.sleep(.1)
else: raise RuntimeError('Old SLAM did not exit')
for proc in Path('/proc').iterdir():
    if proc.name.isdigit():
        try: args=(proc/'cmdline').read_bytes()
        except OSError: continue
        if b'/slam_toolbox/async_slam_toolbox_node' in args:
            raise RuntimeError('SLAM node still running')
log=root/'logs/lidar-pose-recovery-20261013.log'
with log.open('wb') as stream:
    child=subprocess.Popen(['ros2','launch','slam_toolbox','online_async_launch.py',
                            'slam_params_file:='+str(recovery),'use_sim_time:=false'],
                           stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
print(json.dumps({'pid':child.pid,'log':str(log),'base_config':str(base),'recovery_config':str(recovery)}))
