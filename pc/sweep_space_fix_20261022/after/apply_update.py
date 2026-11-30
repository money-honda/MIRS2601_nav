"""Install one verified map-support correction while navigation is cancelled."""
from pathlib import Path
import os,sys,json,signal,subprocess,time,urllib.request,zipfile
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[1]
os.chdir(ROOT)
s=json.load(urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=3));assert not s['active']
target=ROOT/'tools/pin_nav_core.py'
assert target.read_bytes()==(HERE/'baseline_pin_nav_core.py').read_bytes(),'Current navigation core changed'
for name in ('live_scan_safety.py','robot_geometry.py','navigation_policy.py','self_filter_model.py','self_filter_config.json'):
 assert (ROOT/'tools'/name).read_bytes()==(HERE/name).read_bytes(),name+' changed'
with (ROOT/'logs/sweep-space-unit-20261022.log').open('w') as log:
 subprocess.run(['python3','-m','unittest','discover','-s',str(HERE),'-p','test_*.py','-v'],stdout=log,stderr=subprocess.STDOUT,check=True)
with zipfile.ZipFile(ROOT/'backups/before-sweep-space-20261022.zip','x',zipfile.ZIP_DEFLATED) as z:z.write(target,'tools/pin_nav_core.py')
sys.path.insert(0,str(ROOT/'tools'))
from mirs_command import processes,start
ids=processes('pin_navigation.py');assert len(ids)==1,ids
pid=ids[0]
def owned():
 try:
  a=(Path('/proc')/str(pid)/'cmdline').read_bytes().split(b'\0')
  return len(a)>1 and a[1].decode()==str(ROOT/'tools/pin_navigation.py')
 except FileNotFoundError:return False
assert owned()
for sig in (signal.SIGINT,signal.SIGTERM):
 if owned():os.kill(pid,sig)
 end=time.monotonic()+3
 while owned() and time.monotonic()<end:time.sleep(.1)
assert not owned()
temporary=target.with_suffix('.sweep-update.tmp');temporary.write_bytes((HERE/'pin_nav_core.py').read_bytes());temporary.replace(target)
start('nav')
print('Applied sampled-space map support. Navigation restarted idle; map and stop guard preserved.')
