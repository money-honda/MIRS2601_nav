import ast
from pathlib import Path
import yaml

root=Path('/home/mirs2601/mirs260x_migration/tools/mobile-mapping')
original_params=root/'params.yaml'
new_params=root/'params-precise-20261011.yaml'
settings=yaml.safe_load(original_params.read_text())
settings['slam_toolbox']['ros__parameters']['check_min_dist_and_heading_precisely']=True
new_params.write_text(yaml.safe_dump(settings,sort_keys=False))
launch=root/'mapping.launch.py'
backup=root/'mapping.launch.py.bak-before-precise-20261011'
old_text=launch.read_text()
old_reference="str(Path(__file__).with_name('params.yaml'))"
new_reference="str(Path(__file__).with_name('params-precise-20261011.yaml'))"
if old_reference not in old_text:raise RuntimeError('Expected launch parameter path not found; no launch edit made')
if not backup.exists():backup.write_text(old_text)
updated=old_text.replace(old_reference,new_reference)
ast.parse(updated)
launch.write_text(updated)
print('Saved precise parameters and updated launch default; backup retained')
