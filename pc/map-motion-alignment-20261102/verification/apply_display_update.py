"""Replace and restart only the read-only exporter, with drift/idle checks."""
from pathlib import Path
import datetime
import hashlib
import json
import os
import signal
import subprocess
import sys
import time
import urllib.request

ROOT=Path('/home/mirs2601/mirs260x_migration')
PACKAGE=Path(__file__).resolve().parent
EXPECTED=json.loads((PACKAGE/'baseline-hashes.json').read_text())
FILES=['tools/live_map_http.py','tools/scan_display_projection.py']
PIDFILE=ROOT/'logs/live-map-http.pid'
STAMP=datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
BACKUP=ROOT/'backups'/('map-motion-display-'+STAMP)


def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()


def read_json(port,path):
    with urllib.request.urlopen(f'http://127.0.0.1:{port}/{path}',timeout=2) as r:return json.load(r)


def stopped():
    d=read_json(8767,'status');m=d.get('mapping_pause',{})
    assert not d.get('active',True),'Navigation is active'
    assert d.get('guard_fresh') and time.time()-d['updated_at']<1.,'Stale navigation/guard'
    assert m.get('outputs_fresh') and m.get('moving') is False,'Outputs not confirmed stopped'
    assert m.get('predicted_linear_mps')==m.get('predicted_angular_rps')==0.,'Nonzero output prediction'
    return {k:d.get(k) for k in ['active','state','encoder_enabled','obstacle_stop_enabled','mapping_settings_id','drive_settings_id','motion_settings_id']}


def process_identity(pid):
    p=Path('/proc')/str(pid)
    try:
        cmd=p.joinpath('cmdline').read_bytes().split(b'\0')
        args=[x.decode() for x in cmd if x]
        stat=p.joinpath('stat').read_text().rsplit(')',1)[1].split()
        return {'pid':pid,'start_ticks':stat[19],'cwd':str(p.joinpath('cwd').resolve()),'args':args}
    except (OSError,UnicodeError):return None


def stop_exporter(pid):
    identity=process_identity(pid)
    assert identity and identity['cwd']==str(ROOT),'Exporter cwd mismatch'
    assert len(identity['args'])==2 and identity['args'][1] in ('tools/live_map_http.py',str(ROOT/'tools/live_map_http.py')),'Exporter ownership mismatch'
    os.kill(pid,signal.SIGINT)
    for _ in range(60):
        current=process_identity(pid)
        if not current or current['start_ticks']!=identity['start_ticks']:return
        time.sleep(.1)
    raise RuntimeError('Exporter did not exit; no other process was stopped')


def start_exporter():
    subprocess.run([sys.executable,'tools/start_native_map_http.py'],cwd=ROOT,check=True,timeout=15)
    return int(PIDFILE.read_text())


def protected_processes():
    names=('pin_navigation.py','lidar_reference_frame.py','async_slam_toolbox_node','dynamic_map.py',
           'front_obstacle_stop.py','sllidar_node','scan_self_filter.py','pi_map_web.py')
    result={}
    for p in Path('/proc').glob('[0-9]*'):
        d=process_identity(int(p.name))
        if d and any(any(a.endswith(n) for a in d['args']) for n in names):
            result[str(d['pid'])]={'start_ticks':d['start_ticks'],'programs':[a for a in d['args'] if any(a.endswith(n) for n in names)]}
    return result


def verify_scanner_order():
    drivers=[]
    for p in Path('/proc').glob('[0-9]*'):
        d=process_identity(int(p.name))
        if d and any(a.endswith('/sllidar_node') for a in d['args']):drivers.append(d)
    assert len(drivers)==1,'Expected exactly one installed SLLIDAR driver'
    args=drivers[0]['args']
    assert 'inverted:=false' in args and 'angle_compensate:=true' in args and 'frame_id:=laser' in args,'Scanner order/configuration changed'


assert ROOT.is_dir() and PACKAGE!=ROOT
for n,h in EXPECTED.items():assert digest(ROOT/n)==h,'File changed since snapshot: '+n
assert not (ROOT/FILES[1]).exists(),'New helper already exists; inspect before replacing'
assert json.loads((PACKAGE/'ros-test-result.json').read_text())['passed']
verify_scanner_order()
for n in FILES:compile((PACKAGE/'candidate'/n).read_text(),n,'exec')
before=stopped();processes=protected_processes();old_pid=int(PIDFILE.read_text())
BACKUP.mkdir(parents=True)
(BACKUP/'live_map_http.py').write_bytes((ROOT/FILES[0]).read_bytes())
record={'backup':str(BACKUP),'files':FILES,'before':before,'protected_processes_before':processes,'old_exporter_pid':old_pid}
applied=False
try:
    stopped()
    for n in FILES:
        path=ROOT/n;temp=path.with_name(path.name+'.motion-update-tmp')
        temp.write_bytes((PACKAGE/'candidate'/n).read_bytes())
        temp.chmod(path.stat().st_mode & 0o777 if path.exists() else 0o644)
        os.replace(temp,path)
    applied=True
    stop_exporter(old_pid)
    new_pid=start_exporter()
    waiting=time.monotonic()
    while True:
        d=read_json(8768,'state')
        if (d.get('scan_in_map') or {}).get('method')=='tf_motion_compensated':break
        if time.monotonic()-waiting>12:raise RuntimeError('Timed out waiting for ROS discovery and first projected scan')
        time.sleep(.25)
    record['first_projection_wait_s']=time.monotonic()-waiting
    samples=[]
    for _ in range(12):
        d=read_json(8768,'state');p=d.get('scan_in_map')
        if p:
            samples.append({'method':p.get('method'),'points':len(p['points']),
                'age_s':d['server_time']-p['header']['stamp']['sec']-p['header']['stamp']['nanosec']*1e-9,
                'duration_s':p.get('scan_duration_s'),'pose':p['robot_pose']})
        time.sleep(.25)
    assert len(samples)>=6,'No fresh projected scan'
    assert all(s['method']=='tf_motion_compensated' and s['points']>30 and s['age_s']<.6 for s in samples),samples
    after=stopped()
    assert before==after,'Navigation settings/state changed'
    assert protected_processes()==processes,'An unrelated process restarted'
    for n,h in EXPECTED.items():
        if n!=FILES[0]:assert digest(ROOT/n)==h,'Protected source changed: '+n
    record.update(passed=True,new_exporter_pid=new_pid,after=after,samples=samples,
        protected_processes_unchanged=True,protected_sources_unchanged=True,
        deployed_hashes={n:digest(ROOT/n) for n in FILES})
except Exception as error:
    record.update(passed=False,error=str(error))
    if applied:
        current_pid=int(PIDFILE.read_text())
        current=process_identity(current_pid)
        if current:stop_exporter(current_pid)
        (ROOT/FILES[0]).write_bytes((BACKUP/'live_map_http.py').read_bytes())
        helper=ROOT/FILES[1]
        if helper.exists() and digest(helper)==digest(PACKAGE/'candidate'/FILES[1]):helper.unlink()
        record['rollback_exporter_pid']=start_exporter()
        record['rolled_back']=True
    raise
finally:
    (PACKAGE/'deployment.json').write_text(json.dumps(record,indent=2))
print(json.dumps({k:v for k,v in record.items() if k not in ['samples','protected_processes_before']},ensure_ascii=False))
