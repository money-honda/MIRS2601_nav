"""Install the tested one-look controller in stopped preview-only mode."""
from pathlib import Path
import sys,os,json,hashlib,fcntl,subprocess,time,zipfile,datetime
ROOT=Path('/home/mirs2601/mirs260x_migration');HERE=Path(__file__).resolve().parent
TRIAL=ROOT/'updates/person-approach-trial-20261110'
sys.path.insert(0,str(ROOT/'tools'))
from live_view_recovery import owns,stop_owned,get_json
from reload_motion import wait_zero_output

def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def atomic(path,data):
    temp=path.with_name('.'+path.name+'.one-look-'+str(os.getpid()))
    try:
        with temp.open('xb') as f:f.write(data);f.flush();os.fsync(f.fileno())
        temp.chmod(path.stat().st_mode&0o777 if path.exists() else 0o644);os.replace(temp,path)
    finally:
        if temp.exists():temp.unlink()
def status():
    r=subprocess.run([sys.executable,str(ROOT/'tools/camera_approach/control.py'),'status'],
        capture_output=True,text=True,check=True,timeout=12,cwd=ROOT)
    return json.loads(r.stdout)
def launch(state,label):
    args=state['approach']['args'];assert '--enable-motion' not in args
    log=HERE/(label+'-'+datetime.datetime.now().strftime('%H%M%S')+'.log')
    with log.open('xb') as f:p=subprocess.Popen(args,cwd=ROOT,stdin=subprocess.DEVNULL,
        stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
    state['approach'].update(pid=p.pid,log=str(log));(TRIAL/'launch.json').write_text(json.dumps(state,indent=2))
    return p.pid

assert os.environ.get('ROS_DOMAIN_ID')=='90'
manifest=json.loads((HERE/'manifest.json').read_text());test=json.loads((HERE/'ros-test-result.json').read_text())
assert test.get('passed') and test.get('domain')==119 and test.get('final_zero')
unit_log=(HERE/'pi-unit-tests.log').read_text()
assert unit_log.rstrip().endswith('OK') and 'FAILED' not in unit_log and 'Ran 9 tests' in unit_log and 'Ran 6 tests' in unit_log
before_hashes=json.loads((HERE/'before-hashes.json').read_text())
protected={n:h for n,h in before_hashes.items() if n not in manifest['before']}
protected.update({n:sha(ROOT/n) for n in ('tools/pin_navigation.py','tools/pin_nav_core.py','tools/virtual_walls.py','tools/motion_settings.py','firmware/mirs_esp_pio/.pio/build/esp32dev/firmware.bin')})
with (ROOT/'logs/mirs-command.lock').open('a') as lock:
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    assert get_json('http://127.0.0.1:8767/status')['active'] is False
    before=status();assert before['motion_capable'] is False and before['motion_enabled'] is False
    wait_zero_output()
    for name,h in protected.items():assert sha(ROOT/name)==h,name
    for name,h in manifest['before'].items():assert sha(ROOT/name)==h,name
    originals={}
    for name,h in manifest['candidate'].items():
        assert sha(HERE/'candidate'/name)==h,name
        if name not in manifest['before']:assert not (ROOT/name).exists(),name
        originals[name]=(ROOT/name).read_bytes() if (ROOT/name).exists() else None
    state=json.loads((TRIAL/'launch.json').read_text());old=state['approach'];assert owns(old['pid'],Path(old['args'][1]),True)
    camera_pid=state['camera']['pid'];assert owns(camera_pid,Path(state['camera']['args'][1]),True)
    backup=ROOT/'backups'/('before-one-look-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S')+'.zip')
    with zipfile.ZipFile(backup,'x',zipfile.ZIP_DEFLATED) as z:
        for name,data in originals.items():
            if data is not None:z.writestr(name,data)
        z.writestr('launch.json',json.dumps(state))
    stop_owned(old['pid'],Path(old['args'][1]),True)
    try:
        for name in manifest['candidate']:atomic(ROOT/name,(HERE/'candidate'/name).read_bytes())
        pid=launch(state,'preview-one-look');time.sleep(5.)
        after=status();assert after['motion_capable'] is False and after['motion_enabled'] is False
        assert 'one_look' in after and after['max_duration_s'] is None
        wait_zero_output()
        for name,h in protected.items():assert sha(ROOT/name)==h,name
        assert owns(camera_pid,Path(state['camera']['args'][1]),True)
        report=dict(applied=True,motion_started=False,preview_only=True,zero_output_verified=True,
                    camera_preserved=True,protected_files_unchanged=True,backup=str(backup),after=after)
        (HERE/'deployment.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
        print(json.dumps(report,ensure_ascii=False),flush=True)
    except BaseException:
        v=state['approach']
        if owns(v['pid'],Path(v['args'][1]),True):stop_owned(v['pid'],Path(v['args'][1]),True)
        for name,data in originals.items():
            p=ROOT/name
            if not p.exists() or sha(p)!=manifest['candidate'][name]:continue
            if data is None:p.unlink()
            else:atomic(p,data)
        launch(state,'preview-rollback');raise
