"""Stopped navigation-only update. Never starts motion or clears a stop latch."""
import datetime,fcntl,hashlib,importlib.util,json,os,subprocess,sys,time,urllib.request,zipfile
from pathlib import Path
HERE=Path(__file__).resolve().parent
ROOT=Path('/home/mirs2601/mirs260x_migration')
sys.path.insert(0,str(ROOT/'tools'))
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def status():return json.load(urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=2))
def main():
    assert os.environ.get('ROS_DOMAIN_ID')=='90'
    subprocess.run([sys.executable,str(HERE/'test_rotation.py')],check=True,timeout=30)
    from mirs_command import start,processes,EXECUTABLES
    from live_view_recovery import owns,stop_owned
    from reload_motion import wait_zero_output
    spec=importlib.util.spec_from_file_location('baseline',ROOT/'updates/robot-settings-1rad-20261031/apply_update.py')
    base=importlib.util.module_from_spec(spec);spec.loader.exec_module(base)
    target=ROOT/'tools/pin_navigation.py'
    with (ROOT/'logs/mirs-command.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        assert digest(target)=='e26a2d9e54f10c161e3b0e20425d578921add0de4a5f6c0274f839d7261afda9','Unexpected live source'
        assert not (ROOT/'tools/timed_rotation.py').exists()
        assert status()['active'] is False
        ids={k:processes(v) for k,v in EXECUTABLES.items()}
        assert len(ids['nav'])==1 and owns(ids['nav'][0],target,True)
        protected={str(p.relative_to(ROOT)):digest(p) for p in (ROOT/'tools').glob('*') if p.is_file() and p!=target}
        wait_zero_output();guard=base.scan_state();before=status();assert before['active'] is False
        backup=ROOT/'backups'/('before-full-rotation-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'.zip')
        original=target.read_bytes()
        with zipfile.ZipFile(backup,'x',zipfile.ZIP_DEFLATED) as z:
            z.writestr('tools/pin_navigation.py',original);z.writestr('status.json',json.dumps(before))
        stop_owned(ids['nav'][0],target,True)
        try:
            for name in ('timed_rotation.py','pin_navigation.py'):
                p=ROOT/'tools'/name;tmp=p.with_name('.'+name+'.full-rotation-'+str(os.getpid()))
                tmp.write_bytes((HERE/'candidate/tools'/name).read_bytes());tmp.replace(p)
            start('nav');deadline=time.monotonic()+12
            while time.monotonic()<deadline:
                try:
                    after=status()
                    if 'timed_rotation' in after and not after['active'] and after['guard_fresh']:break
                except OSError:pass
                time.sleep(.2)
            else:raise RuntimeError('New navigation did not become ready')
            wait_zero_output();base.scan_state()
            for name in ('motion_settings_id','turn_settings_id','obstacle_stop_enabled','encoder_enabled'):
                assert after[name]==before[name],name
            for name,sha in protected.items():assert digest(ROOT/name)==sha,name
            for kind in ('guard','lidar','filter','map','agent'):assert processes(EXECUTABLES[kind])==ids[kind],kind
            report={'updated':True,'motion_started':False,'backup':str(backup),'before':before,'after':after,
                    'changed_files':['tools/pin_navigation.py','tools/timed_rotation.py']}
            (HERE/'deployment.json').write_text(json.dumps(report,indent=2,ensure_ascii=False));print('DEPLOYED_IDLE',str(backup),flush=True)
        except BaseException:
            for pid in processes(EXECUTABLES['nav']):
                if owns(pid,target,True):stop_owned(pid,target,True)
            target.write_bytes(original)
            module=ROOT/'tools/timed_rotation.py'
            if module.exists():module.unlink()
            start('nav');raise
if __name__=='__main__':main()
