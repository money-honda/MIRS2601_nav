"""Save then restart only this project's mapping group; preserve sensing and guard."""
import json,os,signal,time,urllib.request
from pathlib import Path

def mapping_group(root):
    expected=str(root/'tools/mobile-mapping/mapping-y-forward.launch.py')
    matches=[]
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit():continue
        try:
            args=[os.fsdecode(x) for x in (proc/'cmdline').read_bytes().split(b'\0') if x]
            if expected in args and 'launch' in args:
                pid=int(proc.name)
                if os.getpgid(pid)!=pid:raise RuntimeError('Mapping launcher has no isolated process group')
                matches.append(pid)
        except (FileNotFoundError,ProcessLookupError,PermissionError):pass
    if len(matches)!=1:raise RuntimeError('Expected one running mapping launcher; inspect make status')
    return matches[0]

def wait_idle():
    from encoder_runtime import USE_ENCODERS
    if not USE_ENCODERS:
        from lidar_stationary_check import wait_lidar_stationary
        return wait_lidar_stationary()
    import rclpy
    from std_msgs.msg import Float64MultiArray,Int32MultiArray
    rclpy.init();node=rclpy.create_node('reset_map_stationary_check');diag=[];encoder=[]
    node.create_subscription(Float64MultiArray,'/rc_debug',lambda m:diag.append((time.monotonic(),list(m.data))),10)
    node.create_subscription(Int32MultiArray,'/encoder',lambda m:encoder.append((time.monotonic(),list(m.data[:2]))),10)
    try:
        begin=time.monotonic()
        while time.monotonic()-begin<5:rclpy.spin_once(node,timeout_sec=.1)
        now=time.monotonic();recent=[v for t,v in encoder if now-t<2]
        if node.count_publishers('/cmd_vel')!=0:raise RuntimeError('A motion command is active; stop it before resetting')
        if not diag or now-diag[-1][0]>.5 or len(diag[-1][1])<12:raise RuntimeError('No fresh ESP32 diagnostic data')
        if any(diag[-1][1][i]!=0 for i in (3,4,6,7,8,9)):raise RuntimeError('Motor command/output is not zero')
        if len(recent)<10 or any(max(v[i] for v in recent)-min(v[i] for v in recent)>50 for i in (0,1)):
            raise RuntimeError('Keep the robot stationary before resetting')
    finally:node.destroy_node();rclpy.shutdown()

def reset_map(root,save,start):
    from remote_sensing import REMOTE
    if REMOTE:raise RuntimeError('SLAMはJetsonで動いています。Jetsonで docker compose -f jetson/compose.yaml restart を実行してください')
    group=mapping_group(root)
    # Stop/cancel a browser goal before touching its map/coordinate frame.
    request=urllib.request.Request('http://127.0.0.1:8767/stop',data=b'{}',headers={'Content-Type':'application/json'})
    try:
        with urllib.request.urlopen(request,timeout=2) as response:
            if not json.load(response).get('ok'):raise RuntimeError('Navigation stop was not accepted')
    except OSError as error:raise RuntimeError('Cannot confirm navigation stopped; inspect make nav') from error
    wait_idle()
    save() # Any save error aborts before the map process is stopped.
    members=[]
    for proc in Path('/proc').iterdir():
        if proc.name.isdigit():
            try:
                if os.getpgid(int(proc.name))==group:members.append(int(proc.name))
            except (ProcessLookupError,PermissionError):pass
    os.killpg(group,signal.SIGINT)
    deadline=time.monotonic()+15
    while time.monotonic()<deadline:
        alive=[]
        for pid in members:
            try:
                if (Path('/proc')/str(pid)/'stat').read_text().split(') ',1)[1][0]!='Z':alive.append(pid)
            except FileNotFoundError:pass
        if not alive:break
        time.sleep(.1)
    else:raise RuntimeError('Mapping did not stop; not starting a duplicate process')
    start('map')
    print('New map started: current position is origin; current front is +Y. Previous map was saved.')
