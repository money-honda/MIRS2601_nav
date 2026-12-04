"""Install the verified six-file profile while all affected nodes are stopped."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import zipfile

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
NAMES=('robot_geometry.py','front_obstacle_logic.py','front_obstacle_stop.py',
       'live_scan_safety.py','navigation_policy.py','self_filter_config.json')


def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def affected_processes():
    found=[]
    scripts={'pin_navigation.py','front_obstacle_stop.py','scan_self_filter.py',
             'run_person_approach.py','visual_navigation.py','camera_navigation.py'}
    for p in Path('/proc').iterdir():
        if not p.name.isdigit():continue
        try:
            args=(p/'cmdline').read_bytes().split(b'\0')
            if len(args)>1 and Path(os.fsdecode(args[1])).name in scripts:
                found.append(int(p.name))
        except OSError:pass
    return found


def main():
    assert sys.argv[1:]==['--motor-power-disconnected']
    assert ROOT==Path('/home/mirs2601/mirs260x_migration')
    assert os.environ.get('ROS_DOMAIN_ID')=='90'
    assert not os.environ.get('MIRS_SELF_FILTER_CONFIG')
    manifest=json.loads((HERE/'manifest.json').read_text())
    for name,expected in manifest['baseline'].items():
        assert digest(ROOT/'tools'/name)==expected,('Current Pi file changed',name)
    assert not affected_processes(),('Stop affected nodes first',affected_processes())
    for name,expected in manifest['candidate'].items():
        assert digest(HERE/'candidate'/name)==expected,('Candidate changed',name)
    for path in (HERE/'candidate').glob('*.py'):compile(path.read_bytes(),str(path),'exec')
    with (HERE/'pi-unit-tests.log').open('w') as out:
        subprocess.run(['python3','-m','unittest','discover','-s',str(HERE/'candidate'),'-p','test_*.py','-v'],
                       stdout=out,stderr=subprocess.STDOUT,check=True)
    subprocess.run(['python3',str(HERE/'ros_circular_guard_check.py')],check=True)
    assert not affected_processes()
    backup=ROOT/'backups'/('before-circular-safety-'+time.strftime('%Y%m%d-%H%M%S')+'.zip')
    backup.parent.mkdir(exist_ok=True)
    with zipfile.ZipFile(backup,'x',zipfile.ZIP_DEFLATED) as z:
        for name in NAMES:z.write(ROOT/'tools'/name,'tools/'+name)
        z.writestr('before.json',json.dumps({'baseline':manifest['baseline'],'motor_power_disconnected_confirmed':True}))
    try:
        for name in NAMES:
            dest=ROOT/'tools'/name
            tmp=dest.with_suffix(dest.suffix+'.circular-update')
            tmp.write_bytes((HERE/'candidate'/name).read_bytes())
            tmp.replace(dest)
        for name in NAMES:assert digest(ROOT/'tools'/name)==manifest['candidate'][name]
        protected={name:h for name,h in manifest['baseline'].items() if name not in NAMES}
        assert all(digest(ROOT/'tools'/name)==h for name,h in protected.items())
    except Exception:
        with zipfile.ZipFile(backup) as z:
            for name in NAMES:(ROOT/'tools'/name).write_bytes(z.read('tools/'+name))
        raise
    result={'applied':True,'files':{n:digest(ROOT/'tools'/n) for n in NAMES},
            'backup':str(backup),'policy_version':8,'protected_files_unchanged':True,
            'map_reset':False,'motion_requested':False,'nodes_started':False,
            'hardware_pointcloud_validation':'pending'}
    (ROOT/'tools/circular-safety-installed-20261027.json').write_text(json.dumps(result,indent=2)+'\n')
    (ROOT/'logs/circular-safety-install-20261027.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result),flush=True)


if __name__=='__main__':main()
