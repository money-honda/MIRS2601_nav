"""Install the reviewed turning update, reload at rest, and verify no motion."""
import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import urllib.request
import zipfile

FILES = ('motion_settings.py','navigation_policy.py','pin_nav_core.py',
         'pin_navigation.py','front_obstacle_stop.py')


def sha(data):return hashlib.sha256(data).hexdigest()


def replace(path,data):
    temporary=path.with_name('.'+path.name+'.turn-update-'+str(os.getpid()))
    try:
        with temporary.open('xb') as stream:
            stream.write(data);stream.flush();os.fsync(stream.fileno())
        os.chmod(temporary,path.stat().st_mode & 0o777)
        temporary.replace(path)
    finally:
        if temporary.exists():temporary.unlink()


def nav_state():
    with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=3) as response:
        state=json.load(response)
    if state.get('active') is not False:raise RuntimeError('Stop navigation before applying the update')
    return state


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--apply',action='store_true')
    parser.add_argument('--root',default='/home/mirs2601/mirs260x_migration')
    args=parser.parse_args()
    package=Path(__file__).resolve().parent
    manifest=json.loads((package/'manifest.json').read_text())
    if set(manifest['files'])!=set(FILES):raise RuntimeError('Unexpected update file list')
    for name in FILES:
        data=(package/'candidate/tools'/name).read_bytes()
        if sha(data)!=manifest['files'][name]['after']:raise RuntimeError('Candidate hash mismatch: '+name)
        compile(data,str(package/'candidate/tools'/name),'exec')
    check=subprocess.run([sys.executable,str(package/'test_turn_control.py')],cwd=package,
                         capture_output=True,text=True,timeout=30)
    (package/'native-test-results.txt').write_text(check.stdout+check.stderr)
    if check.returncode:raise RuntimeError('Control tests failed: '+check.stderr)
    print('NATIVE_CONTROL_TESTS_PASSED',flush=True)
    if not args.apply:return
    import fcntl
    root=Path(args.root).resolve()
    sys.path.insert(0,str(root/'tools'))
    from reload_motion import wait_zero_output,reload_motion
    from mirs_command import start,processes
    stamp=datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    backup=root/'backups'/('before-turn-minimum-'+stamp+'.zip')
    report={'backup':str(backup),'files':manifest['files'],'motion_requested':False}
    with (root/'logs/mirs-command.lock').open('a') as lock:
        deadline=time.monotonic()+55
        while True:
            try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB);break
            except BlockingIOError:
                if time.monotonic()>=deadline:raise RuntimeError('Another MIRS command is running')
                time.sleep(.2)
        report['navigation_before']=nav_state()
        original={name:(root/'tools'/name).read_bytes() for name in FILES}
        for name,data in original.items():
            if sha(data)!=manifest['files'][name]['before']:
                raise RuntimeError('Live file changed since review; refusing to overwrite: '+name)
        wait_zero_output()
        with zipfile.ZipFile(backup,'x',compression=zipfile.ZIP_DEFLATED) as archive:
            for name,data in original.items():archive.writestr('tools/'+name,data)
            archive.writestr('state.json',json.dumps(report['navigation_before'],ensure_ascii=False))
        print('BACKUP_SAVED',str(backup),flush=True)
        changed=[]
        try:
            for name in FILES:
                replace(root/'tools'/name,(package/'candidate/tools'/name).read_bytes());changed.append(name)
            reload_motion(root,start,processes)
            import motion_settings
            report['settings']=motion_settings.SETTINGS
            report['settings_id']=motion_settings.MOTION_SETTINGS_ID
            report['navigation_after']=nav_state()
            if not report['navigation_after'].get('motion_settings_match'):
                raise RuntimeError('Navigation and guard settings differ')
            for key,value in report['settings'].items():
                if report['navigation_after'].get(key)!=value:
                    raise RuntimeError('Runtime setting mismatch: '+key)
            wait_zero_output()
            report['success']=True
            report['zero_output_verified_after']=True
        except Exception as error:
            report['error']=str(error)
            for name in changed:
                if sha((root/'tools'/name).read_bytes())!=manifest['files'][name]['after']:
                    report['rollback_error']='Concurrent change prevents automatic rollback: '+name
                    raise
            for name in changed:replace(root/'tools'/name,original[name])
            for name in ('motion_settings','navigation_policy','pin_nav_core'):
                sys.modules.pop(name,None)
            try:
                if not processes('front_obstacle_stop.py'):start('guard')
                if not processes('pin_navigation.py'):start('nav')
                reload_motion(root,start,processes)
                report['rollback']='Original files and settings restored'
            except Exception as rollback_error:report['rollback_error']=str(rollback_error)
            raise
        finally:
            (package/'apply-result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
            print('RESULT',json.dumps(report,ensure_ascii=False),flush=True)


if __name__=='__main__':main()
