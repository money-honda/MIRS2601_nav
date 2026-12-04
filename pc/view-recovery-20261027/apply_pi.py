"""Install startup/display recovery only; preserve running control and map."""
import fcntl
import hashlib
import json
from pathlib import Path
import subprocess
import time
import zipfile

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
EXPECTED='01833971e812ad31bc530ca6f0acf29955daf134cd68dd0c0d2c826bd3a8f479'
NAMES=('live_view_recovery.py','mirs_command.py')


def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    assert ROOT==Path('/home/mirs2601/mirs260x_migration')
    target=ROOT/'tools/mirs_command.py';helper=ROOT/'tools/live_view_recovery.py'
    assert digest(target)==EXPECTED,'Pi startup source changed; inspect before applying'
    assert not helper.exists(),'Recovery helper already exists; inspect before replacing'
    manifest=json.loads((HERE/'manifest.json').read_text())
    for name,h in manifest['candidate'].items():assert digest(HERE/'candidate'/name)==h,name
    with (HERE/'pi-unit-tests.log').open('w') as out:
        subprocess.run(['python3','-m','unittest','discover','-s',str(HERE/'candidate'),'-p','test_*.py','-v'],stdout=out,stderr=subprocess.STDOUT,check=True)
    protected={p.name:digest(p) for p in (ROOT/'tools').iterdir()
               if p.is_file() and p.suffix in ('.py','.json','.xml') and p.name not in NAMES}
    backup=ROOT/'backups'/('before-view-recovery-'+time.strftime('%Y%m%d-%H%M%S')+'.zip')
    with (ROOT/'logs/mirs-command.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        assert digest(target)==EXPECTED
        with zipfile.ZipFile(backup,'x',zipfile.ZIP_DEFLATED) as z:
            z.write(target,'tools/mirs_command.py')
            z.writestr('before.json',json.dumps({'helper_existed':False,'protected':protected}))
        try:
            for name in NAMES:
                path=ROOT/'tools'/name;tmp=path.with_suffix('.view-update')
                tmp.write_bytes((HERE/'candidate'/name).read_bytes());tmp.replace(path)
            assert all(digest(ROOT/'tools'/n)==manifest['candidate'][n] for n in NAMES)
            assert all(digest(ROOT/'tools'/n)==h for n,h in protected.items())
        except Exception:
            with zipfile.ZipFile(backup) as z:target.write_bytes(z.read('tools/mirs_command.py'))
            if helper.exists():helper.unlink()
            raise
    result={'installed':True,'backup':str(backup),'changed_files':{n:digest(ROOT/'tools'/n) for n in NAMES},
            'protected_files_unchanged':True,'runtime_processes_restarted':False,'motion_requested':False,'map_reset':False}
    (ROOT/'logs/view-recovery-install-20261027.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result),flush=True)


if __name__=='__main__':main()
