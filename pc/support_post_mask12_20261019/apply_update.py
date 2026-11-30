"""Install only the explicitly requested post model/profile, without motion."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import urllib.request
import zipfile

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
os.chdir(ROOT)
status=json.load(urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=3))
assert not status['active'],'Cancel navigation before updating'
assert (ROOT/'tools/live_scan_safety.py').read_bytes()==(HERE/'live_scan_safety.py').read_bytes(), 'Unexpected scan safety version'
with (ROOT/'logs/post-mask12-unit-20261019.log').open('w') as log:
    subprocess.run(['python3','-m','unittest','discover','-s',str(HERE),'-p','test_*.py','-v'],stdout=log,stderr=subprocess.STDOUT,check=True)
with zipfile.ZipFile(ROOT/'updates/before-post-mask12-20261019.zip','x',zipfile.ZIP_DEFLATED) as z:
    for name in ('self_filter_model.py','self_filter_config.json'):
        z.write(ROOT/'tools'/name,'tools/'+name)
for name in ('self_filter_model.py','self_filter_config.json'):
    (ROOT/'tools'/name).write_bytes((HERE/name).read_bytes())
sys.path.insert(0,str(ROOT/'tools'))
from mirs_command import processes,start
checks={}
for name in ('scan_self_filter.py','front_obstacle_stop.py','pin_navigation.py'):
    ids=processes(name);assert len(ids)==1,(name,ids);checks[ids[0]]=name

def owned(pid,name):
    try:
        args=(Path('/proc')/str(pid)/'cmdline').read_bytes().split(b'\0')
        return len(args)>1 and Path(os.fsdecode(args[1])).name==name
    except FileNotFoundError:return False

for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGKILL):
    for pid,name in checks.items():
        if owned(pid,name):os.kill(pid,sig)
    until=time.monotonic()+2
    while any(owned(pid,name) for pid,name in checks.items()) and time.monotonic()<until:time.sleep(.1)
assert not any(owned(pid,name) for pid,name in checks.items())
for kind in ('filter','guard','nav'):start(kind)
print('Applied exact 120 mm post boxes; navigation remains idle.')
