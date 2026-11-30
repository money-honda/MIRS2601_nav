"""One body-only approach trial, explicit --run required for physical motion."""
import argparse,fcntl,json,math,os,signal,subprocess,sys,time
from pathlib import Path
HERE=Path(__file__).resolve().parent;ROOT=Path('/home/mirs2601/mirs260x_migration')
sys.path[:0]=[str(ROOT/'tools/camera_approach'),str(ROOT/'tools')]
from gaze_target import target_from_status
from test_policy import guard_problem
from person_approach.person_target import Configuration
from reload_motion import wait_zero_output
from live_view_recovery import require_idle
from robot_shape_settings import SETTINGS as SHAPE_SETTINGS,settings_current

def main():
    parser=argparse.ArgumentParser(description='体検出だけを使用する独立した接近テスト')
    parser.add_argument('--run',action='store_true',help='人物・距離を確認すると実際に走行。省略時は距離確認のみ')
    parser.add_argument('--obstacle-stop',choices=['on','off'],default='on',help='テスト用の周囲障害物停止。初期値on')
    args=parser.parse_args()
    assert os.environ.get('ROS_DOMAIN_ID')=='90','ROS_DOMAIN_ID=90 が必要です'
    # Serialize test invocations. Refuse if normal navigation or another motion owns the robot.
    lock=(ROOT/'logs/body-approach-test.lock').open('w');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    wait_zero_output();require_idle(ROOT)
    import rclpy
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    rclpy.init();node=rclpy.create_node('gaze_test_supervisor');latest={};children=[];clients={}
    # Discover every service during startup, before a face/body or range is locked.
    clients={a:node.create_client(Trigger,'/gaze_test/'+a) for a in ('preview','start','stop','heartbeat')}
    config=Configuration.load(ROOT/'tools/camera_approach/config.json')
    report={'test_only':True,'motion_started':False,'run_requested':args.run,'obstacle_stop':args.obstacle_stop,'shape_settings':SHAPE_SETTINGS.status(),'events':[]}
    def record(key,message):latest[key]=(time.monotonic(),json.loads(message.data))
    subscriptions=[node.create_subscription(String,topic,lambda m,k=k:record(k,m),10)
                   for k,topic in [('controller','/gaze_test/status'),('guard','/front_stop/status'),('body','/gaze_test/target')]]
    def spin(seconds=.03):
        end=time.monotonic()+seconds
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.01)
    def fresh(key):
        row=latest.get(key)
        return row[1] if row and time.monotonic()-row[0]<.4 else None
    def guard_ready():
        if not settings_current():raise RuntimeError('半径・対人距離が変更されました。テストを起動し直してください')
        return guard_problem(fresh('guard'),args.obstacle_stop=='on') is None
    def call(action):
        client=clients[action]
        if not client.wait_for_service(timeout_sec=1):raise RuntimeError('テスト用サービス未接続: '+action)
        future=client.call_async(Trigger.Request());rclpy.spin_until_future_complete(node,future,timeout_sec=.8)
        if not future.done() or future.exception():raise RuntimeError('応答不明。再試行せず停止: '+action)
        result=future.result();report['events'].append({'action':action,'success':result.success,'message':result.message})
        return result
    def alive():
        if any(child.poll() is not None for child in children):raise RuntimeError('テスト処理が終了しました。ログを確認してください')
    stamp=time.strftime('%Y%m%d-%H%M%S');logs=[]
    try:
        for script,options in [('bridge.py',[]),('controller.py',['--obstacle-stop',args.obstacle_stop]+(['--enable-motion'] if args.run else []))]:
            log=(ROOT/'logs'/('gaze-test-'+stamp+'-'+script+'.log')).open('xb');logs.append(log)
            children.append(subprocess.Popen(['python3',str(HERE/script),*options],cwd=ROOT,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
        print('顔向き接近テスト。対象は前方5m以内で1人。最初だけカメラを向いてください。'+('確認後に走行します。' if args.run else '距離確認のみ。走行しません。'),flush=True)
        print(f'機体半径 {SHAPE_SETTINGS.robot_radius_m:g}m / 外縁から人まで {SHAPE_SETTINGS.human_clearance_m:g}m / 中心からの停止距離 {SHAPE_SETTINGS.stop_center_distance_m:g}m',flush=True)
        print('周囲の障害物停止: '+args.obstacle_stop.upper()+' / 点群異常・対象喪失・設定距離での停止は有効',flush=True)
        deadline=time.monotonic()+45;notice=0;reason='起動待ち'
        while time.monotonic()<deadline:
            spin();alive()
            try:
                status=fresh('controller')
                if not status:raise ValueError('テスト処理の接続待ち')
                target_from_status(fresh('body') or {},time.time(),config)
                if not guard_ready():raise ValueError(guard_problem(fresh('guard'),args.obstacle_stop=='on'))
                if node.count_publishers('/cmd_vel')!=0:raise RuntimeError('別の走行指令があります')
                response=call('preview')
                if response.success:break
                reason=response.message
            except ValueError as error:reason=str(error)
            if time.monotonic()-notice>1:print('開始待ち: '+reason,flush=True);notice=time.monotonic()
        else:raise RuntimeError('初回の顔向き・距離確認ができません: '+reason)
        deadline=time.monotonic()+4
        while time.monotonic()<deadline:
            spin();alive();status=fresh('controller') or {}
            if status.get('state') in ('error','at_standoff'):raise RuntimeError(status.get('message'))
            if status.get('state')=='preview' and guard_ready():break
        else:raise RuntimeError('LiDARの追跡を確認できません')
        if not math.isclose(status.get('stop_distance_m',-1),SHAPE_SETTINGS.stop_center_distance_m,rel_tol=0.,abs_tol=1e-9):
            raise RuntimeError('対人停止距離が制御処理と一致しません')
        report['before_start']=status
        report['before_start']['human_clearance_m']=SHAPE_SETTINGS.clearance(status['distance_m'])
        print('顔向きとLiDARの距離を確認: '+str(status.get('distance_m'))+'m',flush=True)
        if args.run:
            if node.count_publishers('/cmd_vel')!=0:raise RuntimeError('別の走行指令があります')
            response=call('start')  # One request only. Never repeat an uncertain start.
            if not response.success:raise RuntimeError(response.message)
            report['motion_started']=True;last_heartbeat=0.
            while True:
                spin();alive();status=fresh('controller')
                if not status:raise RuntimeError('テスト制御の応答が途切れました')
                if not status.get('motion_enabled') and status.get('state') in ('arrived','error','timeout','cancelled','at_standoff'):
                    report['result']=status;break
                if not guard_ready():raise RuntimeError(guard_problem(fresh('guard'),args.obstacle_stop=='on'))
                if time.monotonic()-last_heartbeat>=.25:
                    response=call('heartbeat')
                    if not response.success:raise RuntimeError(response.message)
                    last_heartbeat=time.monotonic()
    except (Exception,KeyboardInterrupt) as error:report['error']=str(error)
    finally:
        # Only the child controller's tested stop service can cancel this trial.
        try:
            if len(children)>1 and children[1].poll() is None:call('stop');spin(.7)
        except Exception as error:report['stop_error']=str(error)
        for child in reversed(children):
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    child.terminate();child.wait(timeout=5)
        node.destroy_node();rclpy.shutdown()
        for log in logs:log.close()
        try:wait_zero_output();report['final_zero_output_verified']=True
        except Exception as error:report['zero_output_error']=str(error)
        (HERE/('result-'+stamp+'.json')).write_text(json.dumps(report,ensure_ascii=False,indent=2))
        print(json.dumps(report,ensure_ascii=False,indent=2),flush=True)

if __name__=='__main__':main()
