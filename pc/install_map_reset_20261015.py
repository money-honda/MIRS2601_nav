from pathlib import Path
import shutil
root=Path('/home/mirs2601/mirs260x_migration')
p=root/'tools/mirs_command.py';s=p.read_text()
if "'reset-map'" in s:raise RuntimeError('Already installed')
shutil.copy2(p,p.with_name(p.name+'.before-reset-map-20261015'))
s=s.replace("'release','nav']","'release','nav','reset-map']")
s=s.replace("elif args.command=='save': save()", "elif args.command=='save': save()\n        elif args.command=='reset-map':\n            from reset_map import reset_map\n            reset_map(ROOT,save,start)")
compile(s,str(p),'exec');p.write_text(s)
p=root/'Makefile';s=p.read_text();shutil.copy2(p,p.with_name('Makefile.before-reset-map-20261015'))
s=s.replace('lidar agent map guard nav up status save release:', 'lidar agent map guard nav up status save release reset-map:')
s=s.replace("\t@echo 'make save   : save map and graph with a timestamp'", "\t@echo 'make save   : save map and graph with a timestamp'\n\t@echo 'make reset-map: save, then reset map at the stationary current pose'")
p.write_text(s)
print('Installed make reset-map. Map has NOT been reset.')
