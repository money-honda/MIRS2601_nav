"""One explicitly authorized right turn via trusted gateway, with heartbeat and stop."""
import argparse,json,math,sys,time,urllib.request
from pathlib import Path
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray
HERE=Path(__file__).resolve().parent
URL='http://127.0.0.1:8767'
def get():return json.load(urllib.request.urlopen(URL+'/status',timeout=.7))
def post(op,body):
    req=urllib.request.Request(URL+'/'+op,json.dumps(body).encode(),{'Content-Type':'application/json'})
    result=json.load(urllib.request.urlopen(req,timeout=.7))
    if not result.get('ok'):raise RuntimeError(str(result))
    return result
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--ready-right-360',action='store_true');args=parser.parse_args()
    if not args.ready_right_360:raise RuntimeError('Physical readiness and right 360 authorization required')
    rclpy.init();node=rclpy.create_node('full_rotation_read_only_evidence')
    assert node.context.get_domain_id()==90
    rows=[];latest={};started=False;result={}
    out=(HERE/'trial.jsonl').open('x')
    def save(kind,data):
        row={'at':time.time(),'mono':time.monotonic(),'kind':kind,'data':data}
        rows.append(row);latest[kind]=(row['mono'],data);out.write(json.dumps(row,allow_nan=False,ensure_ascii=False)+'\n');out.flush()
    subs=[node.create_subscription(Twist,'/cmd_vel_safe',lambda m:save('safe',[m.linear.x,m.angular.z]),10),
          node.create_subscription(Float64MultiArray,'/rc_debug',lambda m:save('diag',[v if math.isfinite(v) else None for v in m.data]),10)]
    begin=time.monotonic()
    try:
        while time.monotonic()-begin<4:rclpy.spin_once(node,timeout_sec=.03)
        assert all(k in latest and time.monotonic()-latest[k][0]<.5 for k in ('safe','diag'))
        assert node.count_publishers('/cmd_vel')==0
        assert all(row['data']==[0.,0.] for row in rows if row['kind']=='safe')
        assert all(len(row['data'])>=13 and all(row['data'][i]==0 for i in (3,4,6,7,8,9)) for row in rows if row['kind']=='diag')
        state=get();assert state['active'] is False and state['max_angular_speed_rad_s']==1.
        plan=post('preview',{'rotation_deg':-360});save('plan',plan)
        profile=plan['rotation']
        assert profile['timing_correction_applied'] is True
        assert abs(profile['nominal_duration_s']-6.456139750779766)<1e-9
        assert profile['angular_command_rad_s']==-1.0
        started=True
        run=post('start',{'plan_id':plan['plan_id']})
        save('start',{'ok':True,'nominal_duration_s':run['rotation']['nominal_duration_s']})
        seq=0;start=time.monotonic();last_beat=0
        print('RIGHT_ROTATION_STARTING: 1 rad/s, corrected 6.456 s; maximum trial 9 s',flush=True)
        while time.monotonic()-start<9:
            rclpy.spin_once(node,timeout_sec=.02);now=time.monotonic()
            if now-last_beat<.2:continue
            state=get();save('navigation',state)
            if not state['active']:
                result={'finished':True,'state':state['state'],'message':state['message'],'rotation':state.get('timed_rotation')};break
            post('heartbeat',{'run_id':run['run_id'],'lease':run['lease'],'seq':seq});seq+=1;last_beat=now
        else:raise RuntimeError('Independent 9-second trial limit')
    finally:
        if started:
            # Always request a stop, including request/status/network failures.
            # Preserve a completed state's message when it is already inactive.
            try:
                if get()['active']:post('stop',{})
            except Exception:
                try:post('stop',{})
                except Exception:pass
        end=time.monotonic()+3
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.03)
        last_safe=latest.get('safe');last_diag=latest.get('diag');now=time.monotonic()
        zero=bool(last_safe and last_diag and now-last_safe[0]<.5 and now-last_diag[0]<.5 and last_safe[1]==[0.,0.] and
                  len(last_diag[1])>=13 and all(last_diag[1][i]==0 for i in (3,4,6,7,8,9)))
        result.update(stopped_zero_verified=zero,raw_publishers=node.count_publishers('/cmd_vel'),actual_angle_measured=False)
        (HERE/'trial-result.json').write_text(json.dumps(result,indent=2,ensure_ascii=False))
        print('TRIAL_RESULT',json.dumps(result,ensure_ascii=False),flush=True)
        out.close();node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
