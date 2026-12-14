"""Bounded, stationary-only recovery of scan acquisition and read-only export."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import urllib.error
import urllib.request


def get_json(url,timeout=2):
    with urllib.request.urlopen(url,timeout=timeout) as response:return json.load(response)


def command(pid):
    return [os.fsdecode(v) for v in (Path('/proc')/str(pid)/'cmdline').read_bytes().split(b'\0') if v]


def owns(pid,target,script=False):
    try:
        args=command(pid);index=1 if script else 0
        if len(args)<=index:return False
        path=Path(args[index])
        if not path.is_absolute():path=(Path('/proc')/str(pid)/'cwd').resolve()/path
        return path.resolve()==target.resolve()
    except (OSError,ValueError):return False


def stop_owned(pid,target,script=False):
    if not owns(pid,target,script):raise RuntimeError('接続元の処理を確認できないため、停止しません')
    for sig in (signal.SIGINT,signal.SIGTERM):
        if owns(pid,target,script):os.kill(pid,sig)
        until=time.monotonic()+3
        while owns(pid,target,script) and time.monotonic()<until:time.sleep(.05)
    if owns(pid,target,script):raise RuntimeError('古い接続の処理が終了しません。ログを確認してください')


def serial_problem(pid,port):
    if not port.exists():raise RuntimeError('LiDARのUSBが認識されていません。USBと補助電源を接続して再実行してください')
    target=port.resolve();serial=[]
    try:
        for fd in (Path('/proc')/str(pid)/'fd').iterdir():
            try:
                value=os.readlink(fd)
                if '/dev/ttyUSB' in value or '/dev/ttyACM' in value:serial.append(value)
            except OSError:pass
    except FileNotFoundError:return 'driver_exited'
    if any('(deleted)' in value for value in serial):return 'deleted_serial'
    if serial and str(target) not in serial:return 'serial_changed'
    if not serial:return 'serial_not_open'
    return None


def require_idle(root):
    """No raw velocity subscription or publisher; observe only safe output."""
    try:
        nav=get_json('http://127.0.0.1:8767/status')
    except (OSError,ValueError):
        # A missing gateway is acceptable only before it has been started.
        if any(owns(int(p.name),root/'tools/pin_navigation.py',True)
               for p in Path('/proc').iterdir() if p.name.isdigit()):
            raise RuntimeError('ナビ状態を確認できません。停止状態を確認してから再実行してください')
        nav={'active':False}
    if nav.get('active') is not False or abs(nav.get('requested_linear_mps',0.))>1e-9:
        raise RuntimeError('走行中は点群の再起動をしません。画面の停止ボタンで止めてから再実行してください')
    import rclpy
    from geometry_msgs.msg import Twist
    rclpy.init();node=rclpy.create_node('live_view_recovery_stationary_check');values=[]
    subscription=node.create_subscription(Twist,'/cmd_vel_safe',lambda m:values.append((m.linear.x,m.angular.z)),10)
    started=time.monotonic()
    try:
        while time.monotonic()-started<12:
            rclpy.spin_once(node,timeout_sec=.05)
            if values and any(abs(v)+abs(w)>1e-9 for v,w in values):
                raise RuntimeError('モーター指令が0ではないため、再起動を中止しました')
            if len(values)>=20 and time.monotonic()-started>=2:break
        if len(values)<20 or node.count_publishers('/cmd_vel')!=0:
            raise RuntimeError('停止出力を確認できません。make upとナビ停止を確認してください')
    finally:
        node.destroy_node();rclpy.shutdown()


def repair_deleted_driver(root,pid,port):
    reason=serial_problem(pid,port)
    if reason is None:return False
    target=root/'install/sllidar_ros2/lib/sllidar_ros2/sllidar_node'
    if not owns(pid,target):raise RuntimeError('別のLiDAR処理が接続先を使用しています。自動停止しません')
    require_idle(root)
    print('USBの古い接続を検出しました。LiDARの接続を復旧します。',flush=True)
    stop_owned(pid,target)
    return True


def probe_streams(timeout=12):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    rclpy.init();node=rclpy.create_node('live_view_scan_check');seen={'raw':set(),'filtered':set()};latest={}
    def receive(key,message):
        stamp=message.header.stamp.sec+message.header.stamp.nanosec*1e-9
        seen[key].add(stamp)
        latest[key]={'stamp':stamp,'finite':sum(math.isfinite(v) and message.range_min<=v<=message.range_max for v in message.ranges)}
    subscriptions=[node.create_subscription(LaserScan,'/scan_raw',lambda m:receive('raw',m),qos_profile_sensor_data),
                   node.create_subscription(LaserScan,'/scan',lambda m:receive('filtered',m),qos_profile_sensor_data)]
    def result():
        now=time.time()
        return {key:{'fresh':len(seen[key])>=2 and -.1<=now-latest.get(key,{}).get('stamp',0)<.8,
                     'scans':len(seen[key]),'finite':latest.get(key,{}).get('finite',0)} for key in seen}
    started=time.monotonic()
    try:
        while time.monotonic()-started<timeout:
            rclpy.spin_once(node,timeout_sec=.05)
            state=result()
            if time.monotonic()-started>=2 and all(v['fresh'] for v in state.values()):return state
        return result()
    finally:node.destroy_node();rclpy.shutdown()


def export_payload_fresh(state):
    now=state.get('server_time',time.time())
    if state.get('server_name')!='live_map_http_readonly':return False
    return (state.get('map') is not None and state.get('scan') is not None and
            state.get('scan_in_map') is not None and
            0<=now-state.get('scan_received_at',0)<3 and
            0<=now-state.get('scan_in_map_received_at',0)<3)


def wait_export(timeout=8):
    until=time.monotonic()+timeout;first=None
    while time.monotonic()<until:
        try:
            state=get_json('http://127.0.0.1:8768/state',1)
            if state.get('server_name')!='live_map_http_readonly':raise RuntimeError('表示用ポートが別の処理に使われています')
            if export_payload_fresh(state):
                stamp=state['scan']['header']['stamp']
                if first is not None and stamp!=first:return True
                first=stamp
        except (OSError,ValueError):pass
        time.sleep(.3)
    return False


def ensure_export(root,processes):
    ids=processes('live_map_http.py')
    if len(ids)>1:raise RuntimeError('表示用の配信処理が重複しています。自動停止しません')
    if ids:
        if wait_export(4):return
        stop_owned(ids[0],root/'tools/live_map_http.py',True)
    subprocess.run(['python3',str(root/'tools/start_native_map_http.py')],cwd=root,check=True)
    if not wait_export(12):
        raise RuntimeError('点群は受信しましたが地図上の表示を確認できません。地図はリセットしていません')


def recover_remote(root,processes):
    """LiDAR and SLAM run in the Jetson container (restart: unless-stopped): only check the streams here."""
    if not processes('front_obstacle_stop.py'):
        raise RuntimeError('Piの起動処理が未実行です。先にmake upを実行してください')
    state=probe_streams()
    if not all(v['fresh'] and v['finite']>=3 for v in state.values()):
        raise RuntimeError('Jetsonからの点群が届いていません。Jetsonの電源・LAN・LiDAR(docker logs mirs-sensing)を確認してください')
    ensure_export(root,processes)
    print('点群と地図表示の更新を確認しました。',flush=True)
    return {'ready':True,'streams':state,'map_reset':False,'motion_requested':False}


def recover_view(root,start,processes,port):
    from remote_sensing import REMOTE
    if REMOTE:return recover_remote(root,processes)
    if not port.exists():raise RuntimeError('LiDARのUSBが認識されていません。USBと補助電源を接続して再実行してください')
    if not processes('front_obstacle_stop.py'):
        raise RuntimeError('Piの起動処理が未実行です。先にmake upを実行してください')
    if not processes('sllidar_node'):require_idle(root)
    start('lidar')
    state=probe_streams()
    if not state['raw']['fresh']:
        ids=processes('sllidar_node')
        if len(ids)!=1:raise RuntimeError('LiDARの処理が複数または未起動のため復旧を中止しました')
        require_idle(root)
        stop_owned(ids[0],root/'install/sllidar_ros2/lib/sllidar_ros2/sllidar_node')
        start('lidar');state=probe_streams()
    if state['raw']['fresh'] and not state['filtered']['fresh']:
        require_idle(root);ids=processes('scan_self_filter.py')
        if len(ids)>1:raise RuntimeError('点群フィルターが重複しています。自動停止しません')
        if ids:stop_owned(ids[0],root/'tools/scan_self_filter.py',True)
        start('filter');state=probe_streams()
    if not all(v['fresh'] and v['finite']>=3 for v in state.values()):
        raise RuntimeError('新しい有効な点群を確認できません。LiDARのUSB・補助電源・フィルターログを確認してください')
    ensure_export(root,processes)
    result={'ready':True,'streams':state,'map_reset':False,'motion_requested':False}
    path=root/'logs'/('view-recovery-'+time.strftime('%Y%m%d-%H%M%S')+'.json')
    path.write_text(json.dumps(result,indent=2))
    print('点群と地図表示の更新を確認しました。表示用接続を維持します。',flush=True)
    return result
