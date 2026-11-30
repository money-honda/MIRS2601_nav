from pathlib import Path
import shutil
root=Path('/home/mirs2601/mirs260x_migration/tools/mobile-mapping')
p=root/'mapping.launch.py'
s=p.read_text()
old='params-precise-20261011.yaml'
new='params-lidar-pose-20261013.yaml'
if old not in s: raise RuntimeError('Unexpected launch configuration')
backup=root/'mapping.launch.py.before-lidar-pose-20261013'
if backup.exists(): raise RuntimeError('Backup already exists')
shutil.copy2(p,backup)
s=s.replace(old,new)
compile(s,str(p),'exec')
p.write_text(s)
print('Saved original launch and selected periodic LiDAR pose correction for future maps')
