"""User-requested rear mask extension. Stationary reload; no motor commands."""
import copy,fcntl,hashlib,importlib.util,json,math,os,subprocess,sys,time
from pathlib import Path
from zipfile import ZipFile
ROOT=Path('/home/mirs2601/mirs260x_migration');HERE=ROOT/'updates/rear-cable-60cm-20261113'
sys.path.insert(0,str(ROOT/'tools'));HERE.mkdir(exist_ok=True)
config_path=ROOT/'tools/self_filter_config.json';model_path=ROOT/'tools/self_filter_model.py'
old_config=config_path.read_bytes();old_model=model_path.read_bytes();data=json.loads(old_config)
assert data['rear_cable_exclusion']['rear_start_m']==.2
assert data['rear_cable_exclusion']['rear_end_m']==.45
assert data['rear_cable_exclusion']['half_width_m']==.25
candidate=copy.deepcopy(data);candidate['rear_cable_exclusion']['rear_end_m']=.60
candidate['rear_cable_exclusion']['note']='2026-11-13 user requested rear 20-60 cm, half-width 25 cm unchanged. Hits outside rectangle retained; forward-only requirement unchanged.'
source=old_model.decode();assert source.count('.20<=near<far<=.45')==1
source=source.replace('.20<=near<far<=.45','.20<=near<far<=.60')
source=source.replace('rear 20-45 cm, width 50 cm.','rear 20-60 cm, width 50 cm.')
candidate_model=HERE/'self_filter_model.py';candidate_model.write_text(source)
(HERE/'self_filter_config.json').write_text(json.dumps(candidate,ensure_ascii=False,indent=2)+'\n')
spec=importlib.util.spec_from_file_location('rear60_candidate',candidate_model)
module=importlib.util.module_from_spec(spec);sys.modules[spec.name]=module;spec.loader.exec_module(module)
model=module.SelfFilterModel(candidate)
# Exercise actual range filtering, not just rectangle geometry.
cases=[('near_boundary',-.20,0,True),('old_boundary',-.45,0,True),('extended',-.55,0,True),
       ('far_boundary',-.60,0,True),('beyond_far',-.601,0,False),('foreground',-.199,0,False),
       ('left_boundary',-.55,.25,True),('left_outside',-.55,.251,False),
       ('right_boundary',-.55,-.25,True),('right_outside',-.55,-.251,False),('front',.55,0,False)]
tests=[]
for name,x,y,masked in cases:
    distance=math.hypot(x,y);angle=math.atan2(y,x)-model.laser[2]
    values,indices,counts=model.filter([distance]+[math.inf]*15,angle,.01,.01,20.)
    actual=not math.isfinite(values[0]);assert actual==masked,(name,values,counts)
    tests.append({'name':name,'masked':actual})
invalid=copy.deepcopy(candidate);invalid['rear_cable_exclusion']['rear_end_m']=.601
try:module.SelfFilterModel(invalid)
except ValueError:tests.append({'name':'reject_beyond_authorized_limit','passed':True})
else:raise AssertionError('Oversized rectangle accepted')
(HERE/'tests.json').write_text(json.dumps(tests,indent=2));print('BOUNDARY_TESTS_PASSED',len(tests),flush=True)
locks=[]
for name in ['mirs-command.lock','body-approach-test.lock']:
    lock=(ROOT/'logs'/name).open('a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB);locks.append(lock)
from reload_motion import wait_zero_output
from live_view_recovery import require_idle,owns,stop_owned,probe_streams
import mirs_command as command
for proc in Path('/proc').iterdir():
    if not proc.name.isdigit():continue
    try:args=proc.joinpath('cmdline').read_bytes().split(b'\0')
    except (FileNotFoundError,PermissionError,ProcessLookupError):continue
    if len(args)>1:
        script=os.fsdecode(args[1])
        if script.startswith(str(ROOT/'updates')) and (script.endswith('/run_test.py') or script.endswith('/run_once.py')):
            raise RuntimeError('人物接近/走行テストを終了してから再実行してください')
wait_zero_output();require_idle(ROOT)
import rclpy
from std_msgs.msg import String
rclpy.init();check=rclpy.create_node('rear60_existing_stop_check');previous_guard={}
def guard_state(m):previous_guard.update(json.loads(m.data))
guard_sub=check.create_subscription(String,'/front_stop/status',guard_state,10)
end=time.monotonic()+4
while time.monotonic()<end:rclpy.spin_once(check,timeout_sec=.05)
check.destroy_node();rclpy.shutdown()
assert previous_guard.get('latched') is False,'保持された異常停止を解除せず中止します'
groups={kind:command.processes(command.EXECUTABLES[kind]) for kind in ['nav','guard','filter']}
scripts={'nav':ROOT/'tools/pin_navigation.py','guard':ROOT/'tools/front_obstacle_stop.py','filter':ROOT/'tools/scan_self_filter.py'}
def start_fresh(kind):
    # The parent owns mirs-command.lock; do not enter the locking CLI again.
    subprocess.run(['python3','-c',
        "import sys;sys.path.insert(0,'tools');import mirs_command as c;c.start(sys.argv[1])",kind],cwd=ROOT,check=True)
for kind,pids in groups.items():
    assert len(pids)==1,(kind,pids)
    assert owns(pids[0],scripts[kind],True),(kind,pids)
# No latent person-approach controller may hold the old, cached mask.
for name in ['launch_approach.py','camera_lidar_navigation.py']:
    assert not command.processes(name),'人物接近の確認ノードを終了してから再実行してください: '+name
assert config_path.read_bytes()==old_config and model_path.read_bytes()==old_model
backup=ROOT/'backups'/('rear-cable-before-60cm-'+time.strftime('%Y%m%d-%H%M%S')+'.zip')
with ZipFile(backup,'x') as z:
    z.writestr('tools/self_filter_config.json',old_config);z.writestr('tools/self_filter_model.py',old_model)
for kind in ['nav','guard','filter']:stop_owned(groups[kind][0],scripts[kind],True)
try:
    for destination,content in [(model_path,source.encode()),(config_path,(json.dumps(candidate,ensure_ascii=False,indent=2)+'\n').encode())]:
        temp=destination.with_suffix(destination.suffix+'.tmp');temp.write_bytes(content);temp.replace(destination)
    for kind in ['filter','guard','nav']:start_fresh(kind)
    wait_zero_output();streams=probe_streams(8)
    assert all(v['fresh'] and v['finite']>=3 for v in streams.values()),streams
except Exception:
    for kind in ['nav','guard','filter']:
        for pid in command.processes(command.EXECUTABLES[kind]):
            if owns(pid,scripts[kind],True):stop_owned(pid,scripts[kind],True)
    config_path.write_bytes(old_config);model_path.write_bytes(old_model)
    for kind in ['filter','guard','nav']:start_fresh(kind)
    raise
# Verify the running filter loaded the new digest, not merely the on-disk file.
import rclpy
from std_msgs.msg import String
rclpy.init();node=rclpy.create_node('rear60_profile_verification');states={}
def receive(key,m):states[key]=json.loads(m.data)
subs=[node.create_subscription(String,topic,lambda m,k=k:receive(k,m),10)
      for k,topic in [('filter','/scan_self_filter/status'),('guard','/front_stop/status')]]
end=time.monotonic()+5
while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
raw_publishers=node.count_publishers('/cmd_vel');node.destroy_node();rclpy.shutdown()
assert states.get('filter',{}).get('profile_sha256')==model.digest,states
assert states['filter'].get('reason')=='filtered' and states['filter'].get('scan_age_s',99)<.5
assert states.get('guard',{}).get('scan_age_s',99)<.5 and raw_publishers==0
wait_zero_output()
report={'rear_start_cm':20,'rear_end_cm':60,'half_width_cm':25,'profile_sha256':model.digest,
        'tests':len(tests),'streams':streams,'backup':str(backup),'motion_started':False,'final_zero_verified':True,'states':states}
(HERE/'verification.json').write_text(json.dumps(report,indent=2));print('REAR60_APPLIED',json.dumps({k:v for k,v in report.items() if k!='states'}),flush=True)
