"""Apply the already-authorized temporary profile with motor battery disconnected."""
import hashlib,json,os,signal,subprocess,sys,time,urllib.request
from pathlib import Path
ROOT=Path('/home/mirs2601/mirs260x_migration');HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'tools'))
import mirs_command as command
from reset_map import mapping_group
assert 'Firmware build succeeded' in (HERE/'prepare.log').read_text()
assert (ROOT/'backups/before-no-encoder-20261027.tar.gz').is_file()
for path,expected in json.loads((HERE/'baseline.json').read_text()).items():
    if path.startswith('firmware/'):continue
    assert hashlib.sha256((ROOT/path).read_bytes()).hexdigest()==expected,path
request=urllib.request.Request('http://127.0.0.1:8767/stop',data=b'{}',headers={'Content-Type':'application/json'})
with urllib.request.urlopen(request,timeout=3) as response:assert json.load(response)['ok']
subprocess.run(['python3',str(HERE/'stationary_probe.py')],check=True,stdout=(HERE/'preflight.log').open('w'))
command.save() # Abort before stopping map or flashing if either map/graph save fails.
print('Previous map and graph saved; stopped commands and zero output verified',flush=True)

def stop_pids(pids,group=False):
    members=[]
    if group:
        for p in Path('/proc').iterdir():
            if not p.name.isdigit():continue
            try:
                if os.getpgid(int(p.name))==pids[0]:members.append(int(p.name))
            except (ProcessLookupError,PermissionError):pass
        os.killpg(pids[0],signal.SIGINT)
    else:
        members=pids
        for pid in pids:os.kill(pid,signal.SIGINT)
    begin=time.monotonic()
    while time.monotonic()-begin<15:
        alive=[]
        for pid in members:
            try:
                if (Path('/proc')/str(pid)/'stat').read_text().split(') ',1)[1][0]!='Z':alive.append(pid)
            except FileNotFoundError:pass
        if not alive:return
        time.sleep(.1)
    raise RuntimeError('Process did not stop: '+str(alive))

stop_pids([mapping_group(ROOT)],group=True)
nav=command.processes('pin_navigation.py');assert len(nav)==1
assert str(ROOT/'tools/pin_navigation.py').encode() in (Path('/proc')/str(nav[0])/'cmdline').read_bytes().split(b'\0')
stop_pids(nav)
agent=command.processes('micro_ros_agent');assert len(agent)==1
agent_args=(Path('/proc')/str(agent[0])/'cmdline').read_bytes().split(b'\0')
port=command.SERIAL/command.PORTS['agent'];assert str(port).encode() in agent_args and port.exists()
stop_pids(agent)
print('Mapping, navigation and ESP32 agent stopped; LiDAR and zero-output guard retained',flush=True)
env=dict(os.environ,PLATFORMIO_CORE_DIR=str(ROOT/'tools/pio-core'))
with (HERE/'platformio-upload.log').open('w') as log:
    subprocess.run([str(ROOT/'tools/pio-env/bin/pio'),'run','-e','esp32dev','-t','upload','--upload-port',str(port)],
        cwd=ROOT/'firmware/mirs_esp_pio',env=env,stdout=log,stderr=subprocess.STDOUT,check=True)
print('ESP32 temporary firmware uploaded',flush=True)
for path in (HERE/'candidate/tools').rglob('*'):
    if not path.is_file() or '__pycache__' in path.parts or path.name.startswith('test_') or path.name=='pillars_only_test_profile.json':continue
    target=ROOT/'tools'/path.relative_to(HERE/'candidate/tools')
    temp=target.with_name(target.name+'.no-encoder-new');temp.write_bytes(path.read_bytes());temp.replace(target)
guard=command.processes('front_obstacle_stop.py');assert len(guard)==1
assert str(ROOT/'tools/front_obstacle_stop.py').encode() in (Path('/proc')/str(guard[0])/'cmdline').read_bytes().split(b'\0')
stop_pids(guard)
command.start('guard');command.start('agent')
# The imported command module was from before replacement; start(map) behavior
# differs only in its additional duplicate-reference check, no reference yet.
from lidar_stationary_check import wait_lidar_stationary
print('New firmware zero output and LiDAR stationary check: '+json.dumps(wait_lidar_stationary()),flush=True)
command.start('map');command.start('nav')
print('Temporary no-encoder profile active; map origin reset to current position, front +Y',flush=True)
