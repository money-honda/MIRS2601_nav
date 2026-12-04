"""Build a complete follow/runtime update while retaining the v9 archive."""
import hashlib
import json
from pathlib import Path
import zipfile

ROOT=Path(__file__).resolve().parent
UPDATE=ROOT/'self_filter_update_20261019'
with zipfile.ZipFile(ROOT/'lidar-person-follow-local-20261018.zip') as old:
    previous=json.loads(old.read('lidar-follow-manifest.json'))
    assert previous['version']=='lidar-person-follow-20261018-v9'
    files={name:old.read(name) for name in previous['sha256'] if name!='build_lidar_follow.py'}
for path in UPDATE.rglob('*'):
    if path.is_file() and '__pycache__' not in path.parts:
        files[path.relative_to(UPDATE).as_posix()]=path.read_bytes()
for name in ('map_clear_evidence.py','dynamic_map.py'):
    files[name]=(ROOT/name).read_bytes()
files['build_self_filter_update.py']=Path(__file__).read_bytes()
manifest={
 'version':'lidar-person-follow-20261019-v11-corner-self-filter-policy7',
 'requires_explicit_motion_start':True,
 'install_files':['self_filter_model.py','scan_self_filter.py','self_filter_config.json',
                  'live_scan_safety.py','navigation_policy.py','mirs_command.py'],
 'required_previous_hashes':{name:previous['sha256'][name] for name in
    ('pin_navigation.py','pin_nav_core.py','navigation_policy.py','front_obstacle_stop.py',
     'front_obstacle_logic.py','robot_geometry.py','live_scan_safety.py','scan_projection.py')},
 'required_previous_mirs_command_sha256':hashlib.sha256((ROOT/'pi-before-self-filter-20261019/tools/mirs_command.py').read_bytes()).hexdigest(),
 'sha256':{name:hashlib.sha256(data).hexdigest() for name,data in files.items()}}
output=ROOT/'lidar-person-follow-self-filter-20261019.zip'
with zipfile.ZipFile(output,'w',zipfile.ZIP_DEFLATED) as z:
    for name,data in files.items():z.writestr(name,data)
    z.writestr('self-filter-manifest.json',json.dumps(manifest,indent=2))
print(output, len(files), 'files')
