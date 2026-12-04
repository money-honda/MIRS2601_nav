from pathlib import Path
import shutil,datetime
root=Path('/home/mirs2601/mirs260x_migration')
def edit(p,old,new):
    s=p.read_text()
    if old not in s: raise RuntimeError('Unexpected source '+str(p))
    shutil.copy2(p,p.with_name(p.name+'.before-front-stop-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S')))
    s=s.replace(old,new); p.write_text(s)
edit(root/'firmware/mirs_esp_pio/src/main.cpp','Twist), "/cmd_vel");','Twist), "/cmd_vel_safe");')
edit(root/'tools/mirs_command.py',"'map':'async_slam_toolbox_node'","'map':'async_slam_toolbox_node','guard':'front_obstacle_stop.py'")
edit(root/'tools/mirs_command.py',"if args and Path(os.fsdecode(args[0])).name==executable:",
     "if args and (Path(os.fsdecode(args[0])).name==executable or (executable.endswith('.py') and len(args)>1 and Path(os.fsdecode(args[1])).name==executable)):")
edit(root/'tools/mirs_command.py',"if kind=='lidar':", "if kind=='guard':\n        command=['python3',str(ROOT/'tools/front_obstacle_stop.py')]\n    elif kind=='lidar':")
edit(root/'tools/mirs_command.py',"['up','lidar','agent','map','status','save']","['up','lidar','agent','map','guard','status','save','release']")
edit(root/'tools/mirs_command.py',"elif args.command=='save': save()", "elif args.command=='save': save()\n        elif args.command=='release':\n            subprocess.run(['ros2','service','call','/front_stop/reset','std_srvs/srv/Trigger','{}'],check=True,timeout=10)")
edit(root/'tools/mirs_command.py',"for kind in ['agent','lidar','map']", "for kind in ['guard','agent','lidar','map']")
edit(root/'tools/mirs_command.py',"else: start(args.command)","else:\n            if args.command=='agent': start('guard')\n            start(args.command)")
p=root/'Makefile'
edit(p,'lidar agent map up status save:', 'lidar agent map guard up status save release:')
for p in [root/'tools/mirs_command.py',root/'tools/front_obstacle_stop.py']:
    compile(p.read_text(),str(p),'exec')
print('Firmware input changed to /cmd_vel_safe; make agent/up starts the guard; make release clears a safe stop latch')
