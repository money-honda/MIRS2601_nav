"""Install the registered-post gap correction; keep the map and 12 cm masks."""
import json,os,signal,subprocess,sys,time,urllib.request,zipfile
from pathlib import Path

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
os.chdir(ROOT)
status=json.load(urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=3))
assert not status['active'],'Cancel navigation before updating'
for name in ('self_filter_model.py','self_filter_config.json'):
    assert (ROOT/'tools'/name).read_bytes()==(HERE/name).read_bytes(),name+' changed'
assert (ROOT/'tools/live_scan_safety.py').read_bytes()==(HERE/'installed_live_scan_safety.py').read_bytes(),'Unexpected safety version'
with (ROOT/'logs/post-gap12-unit-20261019.log').open('w') as log:
    subprocess.run(['python3','-m','unittest','discover','-s',str(HERE),'-p','test_*.py','-v'],stdout=log,stderr=subprocess.STDOUT,check=True)
sys.path.insert(0,str(ROOT/'tools'))
from mirs_command import processes,start
checks={}
for name in ('front_obstacle_stop.py','pin_navigation.py'):
    ids=processes(name);assert len(ids)==1,(name,ids);checks[ids[0]]=name
def owned(pid,name):
    try:
        args=(Path('/proc')/str(pid)/'cmdline').read_bytes().split(b'\0')
        return len(args)>1 and Path(os.fsdecode(args[1])).name==name
    except FileNotFoundError:return False
with zipfile.ZipFile(ROOT/'updates/before-post-gap12-refinement-20261019.zip','x',zipfile.ZIP_DEFLATED) as z:
    z.write(ROOT/'tools/live_scan_safety.py','tools/live_scan_safety.py')
for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGKILL):
    for pid,name in checks.items():
        if owned(pid,name):os.kill(pid,sig)
    until=time.monotonic()+2
    while any(owned(pid,name) for pid,name in checks.items()) and time.monotonic()<until:time.sleep(.1)
assert not any(owned(pid,name) for pid,name in checks.items())
(ROOT/'tools/live_scan_safety.py').write_bytes((HERE/'live_scan_safety.py').read_bytes())
for kind in ('guard','nav'):start(kind)
print('Applied registered-post bounded-gap correction; navigation idle, map preserved.')
