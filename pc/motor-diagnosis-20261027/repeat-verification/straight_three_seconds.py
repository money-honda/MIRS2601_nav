"""One separately authorized straight trial: 15cm goal, maximum 3 seconds."""
import json,math,threading,time,urllib.request
from pathlib import Path
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray,String
HERE=Path('/home/mirs2601/mirs260x_migration/updates/motor-diagnosis-20261027')
BASE='http://127.0.0.1:8767/'

def request(op,data=None,timeout=.6):
    req=urllib.request.Request(BASE+op,data=None if data is None else json.dumps(data).encode(),
        headers={} if data is None else {'Content-Type':'application/json'})
    with urllib.request.urlopen(req,timeout=timeout) as r:return json.load(r)

rclpy.init();node=rclpy.create_node('authorized_three_second_trial_observer')
events=[];states=[];latest={};stop_results=[];stop_timer=None;start_result=None;initial=None;failure=None
def receive(topic,data):
    latest[topic]=(time.monotonic(),data);events.append({'at':time.monotonic(),'topic':topic,'data':data})
subs=[node.create_subscription(Twist,'/cmd_vel_safe',lambda m:receive('safe',[m.linear.x,m.angular.z]),10),
      node.create_subscription(Float64MultiArray,'/rc_debug',lambda m:receive('diag',list(m.data)),10),
      node.create_subscription(String,'/front_stop/status',lambda m:receive('guard',json.loads(m.data)),10)]

def stop():
    # Separate timer thread can stop even if the main diagnostic request stalls.
    for attempt in range(3):
        try:stop_results.append({'at':time.monotonic(),'result':request('stop',{})});return
        except Exception as e:stop_results.append({'at':time.monotonic(),'error':str(e)})

try:
    begin=time.monotonic()
    while time.monotonic()-begin<8.:
        rclpy.spin_once(node,timeout_sec=.02);now=time.monotonic()
        if all(k in latest and now-latest[k][0]<.5 for k in ('diag','safe','guard')):break
    now=time.monotonic()
    assert all(k in latest and now-latest[k][0]<.5 for k in ('diag','safe','guard')),'Missing fresh telemetry'
    diag=latest['diag'][1];assert len(diag)==13 and diag[12]==0.,'Wrong ESP32 mode'
    assert all(math.isfinite(diag[i]) and abs(diag[i])<1e-6 for i in (3,4,6,7,8,9)),'Output not zero'
    assert latest['safe'][1]==[0.,0.] and node.count_publishers('/cmd_vel')==0,'A command is already active'
    state=request('status');assert state['active'] is False
    assert state['motion_settings_match'] and state['map_fresh'] and state['guard_fresh']
    assert state['max_linear_speed_mps']<=.1 and state['reverse_enabled'] is False
    initial=state['pose'];assert initial is not None
    goal=[initial['x']+.15*math.cos(initial['a']),initial['y']+.15*math.sin(initial['a'])]
    assert .05<math.dist((initial['x'],initial['y']),goal)<=.3,'Previous goal no longer within short trial bound'
    preview=request('preview',{'x':goal[0],'y':goal[1]});assert preview['ok']
    print('READY: straight 15cm goal '+str(goal)+'; max 3 seconds; same output settings.',flush=True)
    begin=time.monotonic();stop_timer=threading.Timer(3.,stop);stop_timer.start()
    start_result=request('start',{'plan_id':preview['plan_id']});assert start_result['ok']
    key={'run_id':start_result['run_id'],'lease':start_result['lease']};seq=0;last_status=0.
    while time.monotonic()-begin<2.8:
        rclpy.spin_once(node,timeout_sec=.01);now=time.monotonic()
        if now-last_status<.12:continue
        state=request('status');states.append({'at':now,'status':state});last_status=now
        if not state['active']:break
        if latest['guard'][1].get('latched'):raise RuntimeError('Guard latched')
        if now-latest['diag'][0]>.5:raise RuntimeError('ESP telemetry stale')
        p=state.get('pose');assert p is not None
        if math.dist((p['x'],p['y']),(initial['x'],initial['y']))>.25:raise RuntimeError('25cm bound exceeded')
        delta=math.atan2(math.sin(p['a']-initial['a']),math.cos(p['a']-initial['a']))
        if abs(delta)>.8:raise RuntimeError('Rotation bound exceeded')
        seq+=1;request('heartbeat',{**key,'seq':seq})
except Exception as e:failure=str(e)
finally:
    if start_result is not None or stop_timer is not None:stop()
    if stop_timer is not None:stop_timer.cancel();stop_timer.join(timeout=2.)
    end=time.monotonic()+2.0
    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.02)
    try:final=request('status')
    except Exception as e:final={'error':str(e)}
    diag_rows=[e['data'] for e in events if e['topic']=='diag']
    recent=[e for e in events if e['at']>time.monotonic()-.6]
    final_zero=(not final.get('active',True) and node.count_publishers('/cmd_vel')==0 and
        latest.get('safe',(0,None))[1]==[0.,0.] and
        latest.get('diag') and time.monotonic()-latest['diag'][0]<.5 and
        all(abs(latest['diag'][1][i])<1e-6 for i in (3,4,6,7,8,9)))
    out={'initial':initial,'start_result':{'ok':start_result['ok']} if start_result else None,'failure':failure,
         'final':final,'final_zero':bool(final_zero),'stops':stop_results,'states':states,'events':events,
         'max_pwm':{str(i):max((abs(d[i]) for d in diag_rows if len(d)>i),default=0) for i in (6,7,8,9)}}
    path=HERE/('straight-trial-'+time.strftime('%H%M%S')+'.json');path.write_text(json.dumps(out,ensure_ascii=False,indent=2))
    print(json.dumps({'log':str(path),'failure':failure,'final_zero':bool(final_zero),'max_pwm':out['max_pwm'],
        'nonzero_diag':sum(any(abs(d[i])>1e-6 for i in (3,4,6,7,8,9)) for d in diag_rows),'final_state':final.get('state')},ensure_ascii=False),flush=True)
    node.destroy_node();rclpy.shutdown()
