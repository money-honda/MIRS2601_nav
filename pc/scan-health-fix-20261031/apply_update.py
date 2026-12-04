"""Apply reviewed scan-health fix at verified rest, with backup and rollback."""
import argparse,datetime,hashlib,json,os,subprocess,sys,time,urllib.request,zipfile
from pathlib import Path

FILES=('front_obstacle_logic.py','front_obstacle_stop.py','live_scan_safety.py',
       'navigation_policy.py','pin_navigation.py','scan_pairing.py')
def sha(data):return hashlib.sha256(data).hexdigest() if data is not None else None
def atomic(path,data):
    temp=path.with_name('.'+path.name+'.scan-health-'+str(os.getpid()))
    try:
        with temp.open('xb') as f:f.write(data);f.flush();os.fsync(f.fileno())
        os.chmod(temp,(path.stat().st_mode & 0o777) if path.exists() else 0o644)
        temp.replace(path)
    finally:
        if temp.exists():temp.unlink()
def nav_state():
    with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=3) as f:s=json.load(f)
    if s.get('active') is not False:raise RuntimeError('Navigation must be stopped before applying')
    return s
def main():
    p=argparse.ArgumentParser();p.add_argument('--apply',action='store_true');args=p.parse_args()
    package=Path(__file__).resolve().parent
    manifest=json.loads((package/'manifest.json').read_text())
    if set(manifest['files'])!=set(FILES):raise RuntimeError('Unexpected file list')
    for name in FILES:
        data=(package/'candidate/tools'/name).read_bytes()
        assert sha(data)==manifest['files'][name]['after'],name
        compile(data,name,'exec')
    test=subprocess.run([sys.executable,str(package/'test_scan_health.py')],capture_output=True,text=True,timeout=30)
    (package/'native-test-results.txt').write_text(test.stdout+test.stderr)
    if test.returncode:raise RuntimeError('Native regression tests failed: '+test.stderr)
    isolated=json.loads((package/'ros-test-results.json').read_text())
    if not (isolated.get('success') and isolated.get('final_zero') and isolated.get('domain')==119):
        raise RuntimeError('Isolated ROS tests must pass before deployment')
    print('REGRESSION_AND_ISOLATED_ROS_TESTS_PASSED',flush=True)
    if not args.apply:return
    import fcntl
    root=Path('/home/mirs2601/mirs260x_migration').resolve()
    sys.path.insert(0,str(root/'tools'))
    from reload_motion import wait_zero_output,reload_motion
    from mirs_command import start,processes
    stamp=datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    backup=root/'backups'/('before-scan-health-'+stamp+'.zip')
    report={'backup':str(backup),'files':manifest['files'],'motion_requested':False}
    with (root/'logs/mirs-command.lock').open('a') as lock:
        deadline=time.monotonic()+55
        while True:
            try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB);break
            except BlockingIOError:
                if time.monotonic()>deadline:raise RuntimeError('Another command is running')
                time.sleep(.2)
        report['navigation_before']=nav_state()
        original={name:(root/'tools'/name).read_bytes() if (root/'tools'/name).exists() else None for name in FILES}
        for name,data in original.items():
            if sha(data)!=manifest['files'][name]['before']:raise RuntimeError('Live file changed: '+name)
        for name,digest in manifest['unchanged'].items():
            if sha((root/'tools'/name).read_bytes())!=digest:raise RuntimeError('Dependency changed: '+name)
        wait_zero_output()
        with zipfile.ZipFile(backup,'x',compression=zipfile.ZIP_DEFLATED) as z:
            for name,data in original.items():
                if data is not None:z.writestr('tools/'+name,data)
            z.writestr('manifest.json',json.dumps(manifest))
            z.writestr('state.json',json.dumps(report['navigation_before'],ensure_ascii=False))
        print('BACKUP_SAVED',backup,flush=True)
        changed=[]
        try:
            for name in FILES:
                atomic(root/'tools'/name,(package/'candidate/tools'/name).read_bytes());changed.append(name)
            reload_motion(root,start,processes)
            state=nav_state();report['navigation_after']=state
            if state.get('policy_version')!=13 or not state.get('motion_settings_match'):
                raise RuntimeError('Updated policy is not running in both processes')
            if state.get('motion_settings_id')!=report['navigation_before']['motion_settings_id']:
                raise RuntimeError('User motion settings changed unexpectedly')
            wait_zero_output()
            report.update(success=True,zero_output_verified_after=True)
        except Exception as error:
            report['error']=str(error)
            for name in changed:
                if sha((root/'tools'/name).read_bytes())!=manifest['files'][name]['after']:
                    report['rollback_error']='Concurrent change prevents rollback: '+name
                    raise
            for name in changed:
                target=root/'tools'/name
                if original[name] is None:
                    assert target.parent==root/'tools' and name=='scan_pairing.py'
                    target.unlink()
                else:atomic(target,original[name])
            for name in ('motion_settings','navigation_policy','front_obstacle_logic','live_scan_safety','scan_pairing'):
                sys.modules.pop(name,None)
            try:
                if not processes('front_obstacle_stop.py'):start('guard')
                if not processes('pin_navigation.py'):start('nav')
                reload_motion(root,start,processes);report['rollback']='Original files restored'
            except Exception as rollback_error:report['rollback_error']=str(rollback_error)
            raise
        finally:
            (package/'apply-result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
            print('RESULT',json.dumps(report,ensure_ascii=False),flush=True)
if __name__=='__main__':main()
