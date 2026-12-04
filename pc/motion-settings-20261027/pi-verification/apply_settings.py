"""Back up and apply settings support. Keep stops ON and never command movement."""
from pathlib import Path
import hashlib,json,subprocess,sys,zipfile
ROOT=Path('/home/mirs2601/mirs260x_migration');HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'tools'))
baseline=json.loads((HERE/'baseline.json').read_text())
for path,expected in baseline.items():assert hashlib.sha256((ROOT/path).read_bytes()).hexdigest()==expected,path
subprocess.run(['python3',str(HERE/'test_motion_settings.py')],check=True)
assert (HERE/'ros-guard-result.json').is_file()
import mirs_command as command
before={kind:command.processes(exe) for kind,exe in command.EXECUTABLES.items()}
(HERE/'processes-before.json').write_text(json.dumps(before,indent=2))
from live_view_recovery import require_idle
require_idle(ROOT)
backup=ROOT/'backups/before-motion-settings-20261027.zip'
if backup.exists():raise RuntimeError('Backup exists; inspect before retrying')
changed=[]
for source in (HERE/'candidate/tools').iterdir():
    if not source.is_file() or source.name.startswith('test_') or source.name=='pillars_only_test_profile.json':continue
    rel='tools/'+source.name
    if not (ROOT/rel).exists() or (ROOT/rel).read_bytes()!=source.read_bytes():changed.append(rel)
with zipfile.ZipFile(backup,'w',zipfile.ZIP_DEFLATED) as archive:
    for path in changed:
        if (ROOT/path).exists():archive.write(ROOT/path,path)
    archive.writestr('added-files.json',json.dumps([path for path in changed if not (ROOT/path).exists()]))
for path in changed:
    target=ROOT/path;temporary=target.with_name(target.name+'.motion-new')
    temporary.write_bytes((HERE/'candidate'/path).read_bytes());temporary.replace(target)
print('Backed up; installed '+str(len(changed))+' files',flush=True)
subprocess.run(['bash','tools/mirs-command.sh','reload-motion'],cwd=ROOT,check=True)
subprocess.run(['python3',str(HERE/'stationary_probe.py'),'--after'],stdout=(HERE/'stationary-after.log').open('w'),check=True)
after={kind:command.processes(exe) for kind,exe in command.EXECUTABLES.items()}
for kind in ('lidar','filter','agent','map'):assert before[kind]==after[kind],kind
(HERE/'processes-after.json').write_text(json.dumps(after,indent=2))
manifest={path:hashlib.sha256((ROOT/path).read_bytes()).hexdigest() for path in changed}
(HERE/'deployed-manifest.json').write_text(json.dumps(manifest,indent=2))
print('Settings applied; unchanged sensor/map/ESP processes; no motion commands issued',flush=True)
