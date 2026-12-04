"""Cancel the previous goal, update TF timing logic, restart nav idle."""
import datetime,json,os,shutil,signal,subprocess,time,urllib.request
from pathlib import Path

ROOT=Path('/home/mirs2601/mirs260x_migration')
names=('pin_navigation.py',)
for name in names:
    source=ROOT/'updates/tf-timing-20261015'/name
    compile(source.read_text(),str(source),'exec')

def status():
    with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=3) as r:return json.load(r)

request=urllib.request.Request('http://127.0.0.1:8767/stop',data=b'{}',headers={'Content-Type':'application/json'})
with urllib.request.urlopen(request,timeout=3) as r:assert json.load(r)['ok']
for _ in range(40):
    current=status()
    if not current.get('active'):break
    time.sleep(.1)
else:raise RuntimeError('Navigation did not cancel; source left unchanged')
pids=[]
for entry in Path('/proc').iterdir():
    if not entry.name.isdigit():continue
    try:args=(entry/'cmdline').read_bytes().decode().split('\0')
    except (OSError,UnicodeError):continue
    if len(args)>1 and Path(args[0]).name.startswith('python') and args[1]==str(ROOT/'tools/pin_navigation.py'):
        pids.append(int(entry.name))
if len(pids)!=1:raise RuntimeError('Unexpected navigation processes: '+str(pids))
pid=pids[0];os.kill(pid,signal.SIGINT)
for _ in range(150):
    proc=Path('/proc')/str(pid)
    try:alive=proc.exists() and proc.joinpath('stat').read_text().split()[2]!='Z'
    except OSError:alive=False
    if not alive:break
    time.sleep(.1)
else:raise RuntimeError('Navigation still running; source left unchanged')
backups=[];changed=[]
suffix='.before-tf-timing-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
for name in names:
    target=ROOT/'tools'/name;backup=target.with_name(name+suffix)
    shutil.copy2(target,backup);backups.append((target,backup))
try:
    for target,backup in backups:
        source=ROOT/'updates/tf-timing-20261015'/target.name
        temporary=target.with_name(target.name+'.update-tmp')
        shutil.copy2(source,temporary);os.replace(temporary,target);changed.append((target,backup))
except BaseException:
    for target,backup in reversed(changed):shutil.copy2(backup,target)
    raise
subprocess.run(['bash',str(ROOT/'tools/mirs-command.sh'),'nav'],check=True,timeout=15)
for _ in range(50):
    try:
        current=status()
        if current.get('state')=='idle' and not current.get('active'):break
    except OSError:pass
    time.sleep(.1)
else:raise RuntimeError('Updated source saved, but idle navigation was not confirmed')
print(json.dumps({'backups':[str(backup) for target,backup in backups],'navigation':current},ensure_ascii=False))
