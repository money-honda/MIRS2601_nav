"""Install startup/display helpers only; keep mapping and all drive settings."""
from pathlib import Path
import hashlib,json,sys,zipfile,subprocess
ROOT=Path('/home/mirs2601/mirs260x_migration');HERE=Path(__file__).resolve().parent
baseline=json.loads((HERE/'baseline.json').read_text())
for path,expected in baseline.items():assert hashlib.sha256((ROOT/path).read_bytes()).hexdigest()==expected,path
sys.path.insert(0,str(ROOT/'tools'))
import mirs_command as command
from live_view_recovery import require_idle
require_idle(ROOT)
before={k:command.processes(exe) for k,exe in command.EXECUTABLES.items()}
(HERE/'processes-before.json').write_text(json.dumps(before,indent=2))
backup=ROOT/'backups/before-boot-view-fix-20261029.zip'
if backup.exists():raise RuntimeError('Backup exists; inspect before retry')
with zipfile.ZipFile(backup,'w',zipfile.ZIP_DEFLATED) as z:
    z.write(ROOT/'tools/mirs_command.py','tools/mirs_command.py')
    z.writestr('added-files.json',json.dumps(['tools/view_startup.py']))
for path in ('tools/view_startup.py','tools/mirs_command.py'):
    target=ROOT/path;temporary=target.with_name(target.name+'.boot-new')
    temporary.write_bytes((HERE/'candidate'/path).read_bytes());temporary.replace(target)
subprocess.run(['bash','tools/mirs-command.sh','prepare-view'],cwd=ROOT,check=True)
after={k:command.processes(exe) for k,exe in command.EXECUTABLES.items()}
assert before==after,(before,after)
(HERE/'processes-after.json').write_text(json.dumps(after,indent=2))
for path in ('tools/motion_settings.py','tools/encoder_runtime.json'):
    assert hashlib.sha256((ROOT/path).read_bytes()).hexdigest()==baseline[path]
(HERE/'deployed-manifest.json').write_text(json.dumps({path:hashlib.sha256((ROOT/path).read_bytes()).hexdigest() for path in ('tools/view_startup.py','tools/mirs_command.py')},indent=2))
print('prepare-view ready; sensing, map, control and drive settings preserved.',flush=True)
