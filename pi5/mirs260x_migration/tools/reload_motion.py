"""Reload only guard and navigation, with verified zero command/output first."""
import json,math,time,urllib.request


def wait_zero_output():
    import rclpy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Float64MultiArray
    from encoder_runtime import USE_ENCODERS
    rclpy.init();node=rclpy.create_node('motion_settings_idle_check');safe=[];diag=[]
    subscriptions=[node.create_subscription(Twist,'/cmd_vel_safe',lambda m:safe.append((time.monotonic(),m.linear.x,m.angular.z)),10),
                   node.create_subscription(Float64MultiArray,'/rc_debug',lambda m:diag.append((time.monotonic(),list(m.data))),10)]
    begin=time.monotonic()
    try:
        while time.monotonic()-begin<8:
            rclpy.spin_once(node,timeout_sec=.05);now=time.monotonic()
            if node.count_publishers('/cmd_vel')!=0:raise RuntimeError('走行指令を停止してから設定を反映してください')
            if any(not math.isfinite(v+w) or abs(v)+abs(w)>1e-9 for at,v,w in safe):raise RuntimeError('停止出力を確認できません')
            if any(len(d)<13 or d[12]!=(1. if USE_ENCODERS else 0.) or
                   any(not math.isfinite(d[i]) or abs(d[i])>1e-6 for i in (3,4,6,7,8,9)) for at,d in diag):
                raise RuntimeError('ESP32のモードと左右出力ゼロを確認できません')
            if (now-begin>=2 and len(safe)>=20 and len(diag)>=10 and
                    now-safe[-1][0]<.5 and now-diag[-1][0]<.5 and node.count_publishers('/cmd_vel_safe')==1):return
        raise RuntimeError('停止状態の通信を確認できません。make upを確認してください')
    finally:node.destroy_node();rclpy.shutdown()


def reload_motion(root,start,processes):
    # Import validates the entire edited configuration before touching processes.
    from motion_settings import SETTINGS,MOTION_SETTINGS_ID
    from distance_settings import DISTANCE_SETTINGS_ID
    from robot_geometry import GEOMETRY_SETTINGS_ID
    from turn_settings import TURN_SETTINGS_ID
    from live_view_recovery import owns,stop_owned,get_json
    ids={name:processes(name+'.py') for name in ('pin_navigation','front_obstacle_stop')}
    for name,pids in ids.items():
        if len(pids)>1 or any(not owns(pid,root/'tools'/(name+'.py'),True) for pid in pids):
            raise RuntimeError('別の走行処理があるため設定反映を中止しました')
    if ids['pin_navigation']:
        nav=get_json('http://127.0.0.1:8767/status')
        if nav.get('active') is not False:raise RuntimeError('画面の停止ボタンで移動を終了してから反映してください')
    wait_zero_output()
    for name in ('pin_navigation','front_obstacle_stop'):
        for pid in ids[name]:stop_owned(pid,root/'tools'/(name+'.py'),True)
    start('guard');start('nav')
    deadline=time.monotonic()+8
    while time.monotonic()<deadline:
        try:
            state=get_json('http://127.0.0.1:8767/status')
            if (state.get('geometry_settings_id')==GEOMETRY_SETTINGS_ID and state.get('geometry_settings_match')) and state.get('motion_settings_id')==MOTION_SETTINGS_ID and state.get('motion_settings_match') and state.get('guard_fresh') and state.get('active') is False and state.get('provisional_distance_correction',{}).get('settings_id')==DISTANCE_SETTINGS_ID and state.get('turn_settings_id')==TURN_SETTINGS_ID:
                print('Motion settings reloaded: '+json.dumps(SETTINGS),flush=True)
                return
        except (OSError,ValueError):pass
        time.sleep(.2)
    raise RuntimeError('再起動後の設定を確認できません。make statusとログを確認してください')
