from pathlib import Path
import shutil,datetime
root=Path('/home/mirs2601/mirs260x_migration')
def edit(p,old,new):
    s=p.read_text()
    if old not in s:raise RuntimeError('Unexpected source: '+str(p))
    shutil.copy2(p,p.with_name(p.name+'.before-pin-navigation-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S')))
    s=s.replace(old,new);p.write_text(s)
p=root/'tools/mirs_command.py'
edit(p,"'guard':'front_obstacle_stop.py'","'guard':'front_obstacle_stop.py','nav':'pin_navigation.py'")
edit(p,"if kind=='guard':","if kind=='nav':\n        command=['python3',str(ROOT/'tools/pin_navigation.py')]\n    elif kind=='guard':")
edit(p,"'save','release']","'save','release','nav']")
edit(p,"['guard','agent','lidar','map']","['guard','agent','lidar','map','nav']")
edit(root/'Makefile','lidar agent map guard up status save release:', 'lidar agent map guard nav up status save release:')
compile(p.read_text(),str(p),'exec')
print('make up starts goal navigation in idle mode; make nav starts only the goal service')
