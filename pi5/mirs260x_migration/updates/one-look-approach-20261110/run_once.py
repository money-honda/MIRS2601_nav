"""User-authorized one-shot approach until 1 m; restore preview-only afterwards.

No direct velocity publisher or raw command subscription. Only the tested
controller's preview/start/stop services can initiate a motion command.
"""
import datetime,hashlib,json,math,os,signal,subprocess,sys,time,urllib.request
from pathlib import Path
ROOT=Path('/home/mirs2601/mirs260x_migration')
P=ROOT/'updates/one-look-approach-20261110'
SCRIPT=ROOT/'updates/person-approach-trial-20261110/launch_approach.py'
assert os.environ.get('ROS_DOMAIN_ID')=='90'
sys.path[:0]=[str(ROOT/'tools/camera_approach'),str(ROOT/'tools')]
from local_approach_settings import ApproachSettings
from reload_motion import wait_zero_output
settings=ApproachSettings(linear_mps=.10,angular_rps=.40,max_duration_s=None,stop_distance_m=1.)
assert settings.linear_mps<=.20 and settings.angular_rps<=.50 and settings.max_duration_s is None
manifest=json.loads((P/'trial-source-hashes.json').read_text())
for name,digest in manifest.items():
    assert hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==digest,name
wait_zero_output()
with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=3) as r:nav=json.load(r)
assert nav.get('active') is False
stamp=datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
report={'motion_authorization':'User requested approach until 1 m; physical readiness required before running',
        'motion_started':False,'settings':settings.__dict__,'events':[]}
state=json.loads((ROOT/'updates/person-approach-trial-20261110/launch.json').read_text());oldpid=state['approach']['pid']

def running(proc):
    try:return proc.joinpath('stat').read_text().split(') ',1)[1].split()[0]!='Z'
    except FileNotFoundError:return False

def stop_process(pid,expect_preview=False):
    proc=Path('/proc')/str(pid)
    argv=[x.decode() for x in (proc/'cmdline').read_bytes().split(b'\0') if x]
    assert proc.stat().st_uid==os.getuid() and len(argv)>1 and argv[1]==str(SCRIPT)
    if expect_preview:assert '--enable-motion' not in argv
    os.kill(pid,signal.SIGINT);deadline=time.monotonic()+10
    while running(proc) and time.monotonic()<deadline:time.sleep(.1)
    if running(proc):raise RuntimeError('Controller has not stopped')
def launch(enable,label):
    log=ROOT/'logs'/('camera-person-'+label+'-'+stamp+'.log')
    with log.open('xb') as out:
        args=['python3',str(SCRIPT)]+(['--enable-motion'] if enable else [])
        child=subprocess.Popen(args,cwd=ROOT,stdin=subprocess.DEVNULL,stdout=out,stderr=subprocess.STDOUT,start_new_session=True)
    return child,log

import rclpy
from std_msgs.msg import String,Float64MultiArray
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger
rclpy.init();node=rclpy.create_node('authorized_person_trial_observer')
assert node.context.get_domain_id()==90
latest={};trace=[];safe=[];diag=[];clients={};child=None;changed=False
def record(kind,message):
    value=json.loads(message.data);latest[kind]=(time.monotonic(),value)
    if kind in ('controller','guard'):trace.append({'at':time.time(),'kind':kind,'value':value})
subs=[node.create_subscription(String,'/camera_approach/status',lambda m:record('controller',m),10),
      node.create_subscription(String,'/front_stop/status',lambda m:record('guard',m),10),
      node.create_subscription(String,'/person_target',lambda m:record('person',m),1),
      node.create_subscription(Twist,'/cmd_vel_safe',lambda m:safe.append((time.time(),m.linear.x,m.angular.z)),10),
      node.create_subscription(Float64MultiArray,'/rc_debug',lambda m:diag.append((time.time(),list(m.data))),10)]
def fresh(kind):
    row=latest.get(kind)
    return row[1] if row and time.monotonic()-row[0]<.4 else None
def age_ok(value,limit=.30):return isinstance(value,(int,float)) and math.isfinite(value) and -.1<=value<=limit
def spin(seconds):
    end=time.monotonic()+seconds
    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.02)
def call(action):
    if action not in clients:clients[action]=node.create_client(Trigger,'/camera_approach/'+action)
    c=clients[action]
    if not c.wait_for_service(timeout_sec=3):raise RuntimeError('Service unavailable: '+action)
    future=c.call_async(Trigger.Request());rclpy.spin_until_future_complete(node,future,timeout_sec=3)
    if not future.done() or future.exception():raise RuntimeError('Uncertain service outcome: '+action)
    result=future.result();report['events'].append({'action':action,'success':result.success,'message':result.message,'at':time.time()})
    return result
def guard_ready():
    g=fresh('guard')
    return (g and not g.get('latched') and g.get('scan_reason')=='clear'
            and age_ok(g.get('scan_age_s'),.35) and g.get('scan_health_source')=='verified_raw')
def person_ready():
    p=fresh('person')
    return (p and p.get('detected') and p.get('identity_confirmed') and p.get('person_id')=='P02'
            and age_ok(time.time()-p['stamp'],.45))

def preflight_reasons():
    reasons=[]
    g=fresh('guard');p=fresh('person');s=fresh('controller')
    if not s or not s.get('motion_capable'):reasons.append('走行処理の準備待ち')
    if not g:reasons.append('LiDAR監視状態が届いていません')
    else:
        if not age_ok(g.get('scan_age_s'),.35):reasons.append('LiDARの点群が古い: '+str(g.get('scan_age_s'))+'秒。USB・補助電源とLiDAR処理を確認してください')
        elif g.get('scan_reason')!='clear':reasons.append('前方の点群判定: '+str(g.get('scan_reason')))
        if g.get('latched'):reasons.append('停止が保持されています')
        if g.get('scan_health_source')!='verified_raw':reasons.append('点群の検証待ち')
    if not person_ready():reasons.append('P02の初回確認待ち。対象の方が一度カメラを向いてください')
    if node.count_publishers('/cmd_vel')!=0:reasons.append('別の走行指令が存在します')
    return reasons

try:
    deadline=time.monotonic()+6
    while time.monotonic()<deadline:
        spin(.02)
        if fresh('controller'):break
    assert fresh('controller') and fresh('controller').get('motion_capable') is False, 'Preview-only controller status not discovered'
    stop_process(oldpid,True);changed=True
    child,log=launch(True,'trial-enabled');report['enabled_pid']=child.pid;report['enabled_log']=str(log)
    latest.pop('controller',None)  # Require status from the replacement process.
    print('開始確認中。P02の方は一度カメラを向いてください。点群も確認します。',flush=True)
    report['preflight_checks']=[];last_notice=0.
    deadline=time.monotonic()+30
    while time.monotonic()<deadline:
        spin(.05)
        if child.poll() is not None:raise RuntimeError('Trial controller exited')
        s=fresh('controller')
        if time.monotonic()-last_notice>=1.:
            reasons=preflight_reasons()
            report['preflight_checks'].append({'at':time.time(),'reasons':reasons})
            if reasons:print('開始待ち: '+' / '.join(reasons),flush=True)
            last_notice=time.monotonic()
        if s and s.get('motion_capable') and person_ready() and guard_ready() and node.count_publishers('/cmd_vel')==0:
            result=call('preview')
            if result.success:break
            # A refused preview never arms motion. Recheck a fresh face/scan pair.
            print('距離の確認待ち: '+result.message,flush=True)
            spin(.1)
    else:raise RuntimeError('開始条件を満たしていません: '+' / '.join(preflight_reasons())+' / 人物方向の距離を確認できませんでした')
    deadline=time.monotonic()+10;stable=0
    while time.monotonic()<deadline:
        spin(.05);s=fresh('controller')
        if s and s.get('state') in ('error','at_standoff'):raise RuntimeError('Preview stopped: '+s.get('message',''))
        detail=(s or {}).get('distance_details') or {}
        ready=(s and s.get('state')=='preview' and s.get('map_required') is False
               and 1.30<s.get('distance_m',0.)<1.80 and (s.get('one_look') or {}).get('confirmed_once') and s.get('person_id')=='P02'
               and age_ok(detail.get('scan_age_s'),.25) and guard_ready())
        stable=stable+1 if ready else 0
        if stable>=2:break  # The controller already required >=5 exposures over >=1 s.
    else:raise RuntimeError('Stable distance preview conditions not met')
    assert node.count_publishers('/cmd_vel')==0
    report['before_start']=dict(fresh('controller'))
    print('STABLE_PERSON_AND_DISTANCE_VERIFIED_STARTING_ONE_TRIAL',json.dumps(report['before_start'],ensure_ascii=False),flush=True)
    report['start_requested_at']=time.time()
    # One request only; never retry an uncertain start outcome.
    result=call('start')
    if not result.success:raise RuntimeError('Start refused: '+result.message)
    report['motion_started']=True;last_heartbeat=0.
    while True:
        spin(.03);s=fresh('controller')
        if child.poll() is not None or not s:
            report['abort_reason']='Controller stopped or status became stale';break
        if not guard_ready():
            report['abort_reason']='Clear, fresh scan was lost';break
        if any(not all(math.isfinite(x) for x in (v,w)) or v<0 or v>.200001 or abs(w)>.500001
               for at,v,w in safe if at>=report['start_requested_at']):
            report['abort_reason']='Unexpected safe output';break
        if (s and s.get('updated_at',0)>=report['start_requested_at'] and
                not s.get('motion_enabled') and s.get('state') in ('arrived','error','timeout','cancelled','at_standoff')):
            report['controller_result']=dict(s);break
        if time.monotonic()-last_heartbeat>.25:
            heartbeat=call('heartbeat')
            if not heartbeat.success:
                report['abort_reason']='Controller heartbeat was rejected';break
            last_heartbeat=time.monotonic()
    s=fresh('controller')
    if not s or s.get('motion_enabled') or report.get('abort_reason'):call('stop')
    spin(.8)
    report['last_controller_status']=fresh('controller')
except Exception as error:
    report['error']=repr(error)
finally:
    if changed:
        # Stop through the tested service, then terminate the bounded controller
        # and restore the hard preview-only startup even after an aborted trial.
        try:
            s=fresh('controller')
            if s and (s.get('motion_enabled') or s.get('armed')):call('stop');spin(.7)
        except Exception as e:report['stop_service_error']=str(e)
        if child is not None and child.poll() is None:
            try:stop_process(child.pid)
            except Exception as e:report['stop_process_error']=str(e)
        if child is None or child.poll() is not None:
            restored,restored_log=launch(False,'preview-restored')
            state['approach'].update(pid=restored.pid,log=str(restored_log),args=['python3',str(SCRIPT)])
            (ROOT/'updates/person-approach-trial-20261110/launch.json').write_text(json.dumps(state,indent=2))
            report['restored_preview_pid']=restored.pid;spin(1.2)
        report['raw_command_publishers_after']=node.count_publishers('/cmd_vel')
    report['trace']=trace;report['safe_outputs']=safe;report['firmware_diagnostics']=diag
    report['report_file']=str(P/('real-person-trial-'+stamp+'.json'))
    node.destroy_node();rclpy.shutdown()
    try:wait_zero_output();report['final_zero_output_verified']=True
    except Exception as e:report['final_zero_output_error']=str(e)
    Path(report['report_file']).write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print('TRIAL_RESULT',json.dumps({k:v for k,v in report.items() if k not in ('trace','safe_outputs','firmware_diagnostics')},ensure_ascii=False,indent=2),flush=True)
