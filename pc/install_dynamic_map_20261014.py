from pathlib import Path
import shutil,subprocess,time,datetime
root=Path('/home/mirs2601/mirs260x_migration')
def edit(p,old,new):
    s=p.read_text()
    if old not in s: raise RuntimeError('Unexpected source '+str(p))
    backup=p.with_name(p.name+'.before-dynamic-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S'))
    shutil.copy2(p,backup)
    s=s.replace(old,new)
    compile(s,str(p),'exec'); p.write_text(s)
edit(root/'tools/map_ssh_stream.py',"('/map', OccupancyGrid, latched)","('/map_dynamic', OccupancyGrid, latched)")
edit(root/'tools/map_ssh_stream.py',"def callback(msg, topic=topic):","def callback(msg, topic=topic):\n        if topic == '/map_dynamic': topic = '/map'")
edit(root/'tools/mirs_command.py',"'--ros-args','-p','save_map_timeout:=10.0'","'--ros-args','-r','map:=/map_dynamic','-p','save_map_timeout:=10.0'")
p=root/'tools/mobile-mapping/mapping-y-forward.launch.py'
edit(p,'from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription',
     'from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess')
edit(p,'return LaunchDescription(arguments + [',
     "return LaunchDescription(arguments + [\n        ExecuteProcess(cmd=['python3', str(Path(__file__).resolve().parent.parent / 'dynamic_map.py')], output='screen'),")
log=root/'logs/dynamic-map-20261014.log'
with log.open('wb') as stream:
    child=subprocess.Popen(['python3',str(root/'tools/dynamic_map.py')],cwd=root,
                           stdin=subprocess.DEVNULL,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
time.sleep(3)
if child.poll() is not None: raise RuntimeError(log.read_text())
print('Dynamic map PID',child.pid,'log',log)
