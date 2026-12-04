"""Apply the OFF grid fix, reload while idle, and preview only; never start."""
from pathlib import Path
import hashlib,json,math,subprocess,sys,time,urllib.error,urllib.request,zipfile
ROOT=Path('/home/mirs2601/mirs260x_migration');HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'tools'))
baseline=json.loads((HERE/'baseline.json').read_text())
for path,expected in baseline.items():assert hashlib.sha256((ROOT/path).read_bytes()).hexdigest()==expected,path
import mirs_command as command
from live_view_recovery import require_idle
before={k:command.processes(exe) for k,exe in command.EXECUTABLES.items()}
(HERE/'processes-before.json').write_text(json.dumps(before,indent=2))
require_idle(ROOT)
changed=['tools/pin_nav_core.py','tools/motion_settings.py']
backup=ROOT/'backups/before-off-grid-fix-20261027.zip'
if backup.exists():raise RuntimeError('Backup already exists; inspect before retry')
with zipfile.ZipFile(backup,'w',zipfile.ZIP_DEFLATED) as z:
    for path in changed:z.write(ROOT/path,path)
for path in changed:
    target=ROOT/path;temp=target.with_name(target.name+'.off-grid-new')
    temp.write_bytes((HERE/'candidate'/path).read_bytes());temp.replace(target)
subprocess.run(['bash','tools/mirs-command.sh','reload-motion'],cwd=ROOT,check=True)
subprocess.run(['python3',str(HERE/'stationary_probe.py'),'--after'],stdout=(HERE/'stationary-after.log').open('w'),check=True)

def get_status():
    with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=3) as r:return json.load(r)
def post(op,data):
    req=urllib.request.Request('http://127.0.0.1:8767/'+op,data=json.dumps(data).encode(),headers={'Content-Type':'application/json'})
    try:
        with urllib.request.urlopen(req,timeout=3) as r:return json.load(r)
    except urllib.error.HTTPError as e:return json.load(e)

attempts=[]
try:
    for attempt in range(6):
        state=get_status();assert state['active'] is False
        assert state['obstacle_stop_enabled'] is False and state['motion_settings_match'] is True
        p=state['pose'];assert p is not None
        target={'x':p['x']+.25*math.cos(p['a']),'y':p['y']+.25*math.sin(p['a'])}
        result=post('preview',target);attempts.append({'request':target,'result':result})
        if result.get('ok'):break
        time.sleep(.5)
    else:raise RuntimeError('Read-only route preview failed: '+json.dumps(attempts))
    assert len(result['path'])==2,result
    assert get_status()['active'] is False
finally:
    cancelled=post('stop',{})
    (HERE/'preview-result.json').write_text(json.dumps({'attempts':attempts,'cancel':cancelled,'start_called':False},indent=2))
after={k:command.processes(exe) for k,exe in command.EXECUTABLES.items()}
for kind in ('lidar','filter','agent','map'):assert before[kind]==after[kind],kind
(HERE/'processes-after.json').write_text(json.dumps(after,indent=2))
(HERE/'deployed-manifest.json').write_text(json.dumps({path:hashlib.sha256((ROOT/path).read_bytes()).hexdigest() for path in changed},indent=2))
print('OFF active; actual route preview succeeded, then cancelled. No start/drive command. Map/sensor/ESP processes preserved.',flush=True)
