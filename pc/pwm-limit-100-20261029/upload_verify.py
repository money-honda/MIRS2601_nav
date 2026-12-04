"""Upload only after operator disconnected motor battery; no motion test."""
from pathlib import Path
import hashlib,json,os,subprocess,sys,time,urllib.request
ROOT=Path('/home/mirs2601/mirs260x_migration');HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'tools'))
import mirs_command as command
from live_view_recovery import stop_owned,command as proc_command
from reload_motion import wait_zero_output
build=json.loads((HERE/'build-result.json').read_text());assert build['build_success'] and build['pwm_limit_both']==100
baseline=json.loads((HERE/'baseline.json').read_text())
for path,h in baseline.items():
    if path.endswith('open_loop_control.hpp'):continue
    assert hashlib.sha256((ROOT/path).read_bytes()).hexdigest()==h,path
header=ROOT/'firmware/mirs_esp_pio/include/open_loop_control.hpp'
assert hashlib.sha256(header.read_bytes()).hexdigest()==build['source_sha256']
assert json.loads((ROOT/'tools/encoder_runtime.json').read_text())['use_encoders'] is False
req=urllib.request.Request('http://127.0.0.1:8767/stop',data=b'{}',headers={'Content-Type':'application/json'})
with urllib.request.urlopen(req,timeout=2) as r:assert json.load(r)['ok']
wait_zero_output()
before={k:command.processes(exe) for k,exe in command.EXECUTABLES.items()}
(HERE/'processes-before.json').write_text(json.dumps(before,indent=2))
nav=before['nav'];agent=before['agent'];assert len(nav)==len(agent)==1
port=command.SERIAL/command.PORTS['agent'];assert port.exists()
args=proc_command(agent[0]);assert str(port) in args and Path(args[0]).name=='micro_ros_agent'
entries=(Path('/proc')/str(agent[0])/'environ').read_bytes().split(b'\0');assert b'ROS_DOMAIN_ID=90' in entries
print('Stop/zero verified. Keeping LiDAR, map and guard; releasing ESP32 USB.',flush=True)
stop_owned(nav[0],ROOT/'tools/pin_navigation.py',True)
stopped_agent=False;upload_ok=False
try:
    stop_owned(agent[0],Path(args[0]));stopped_agent=True
    env=dict(os.environ,PLATFORMIO_CORE_DIR=str(ROOT/'tools/pio-core'))
    with (HERE/'upload.log').open('w') as log:
        subprocess.run([str(ROOT/'tools/pio-env/bin/pio'),'run','-e','esp32dev','-t','upload','--upload-port',str(port)],
            cwd=ROOT/'firmware/mirs_esp_pio',env=env,stdout=log,stderr=subprocess.STDOUT,check=True)
    upload_ok=True
    print('ESP32 upload succeeded; restoring communication in idle state.',flush=True)
finally:
    if stopped_agent:command.start('agent')
    command.start('nav')
assert upload_ok
# Fresh diagnostics after the reboot; no raw velocity subscription/publisher.
import rclpy
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import Twist
rclpy.init();node=rclpy.create_node('pwm100_upload_stationary_verify');diags=[];safe=[]
subs=[node.create_subscription(Float64MultiArray,'/rc_debug',lambda m:diags.append((time.monotonic(),list(m.data))),10),
      node.create_subscription(Twist,'/cmd_vel_safe',lambda m:safe.append((time.monotonic(),m.linear.x,m.angular.z)),10)]
try:
    begin=time.monotonic()
    while time.monotonic()-begin<12:
        rclpy.spin_once(node,timeout_sec=.05);now=time.monotonic()
        assert node.count_publishers('/cmd_vel')==0,'Unexpected active command'
        assert all(v==0. and w==0. for at,v,w in safe),'Nonzero safe output'
        assert all(len(d)==13 and d[12]==0. and d[10]==d[11]==1. and
                   all(d[i]==0. for i in (3,4,6,7,8,9)) for at,d in diags),'Unexpected ESP output/mode'
        if (len(diags)>=20 and len(safe)>=30 and now-diags[-1][0]<.5 and now-safe[-1][0]<.5):break
    else:raise RuntimeError('No fresh zero diagnostics after upload')
    with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=3) as r:state=json.load(r)
    assert state['active'] is False and state['motion_settings_match']
    after={k:command.processes(exe) for k,exe in command.EXECUTABLES.items()}
    for kind in ('lidar','filter','map','guard'):assert before[kind]==after[kind],kind
    for path in ('tools/motion_settings.py','tools/encoder_runtime.json','tools/navigation_policy.py'):
        assert hashlib.sha256((ROOT/path).read_bytes()).hexdigest()==baseline[path],path
    report={'uploaded':True,'pwm_limit_both':100,'build':build,'status':state,'diags':len(diags),'safe_samples':len(safe),
            'last_diag':diags[-1][1],'last_safe':safe[-1][1:],'raw_publishers':node.count_publishers('/cmd_vel'),
            'before':before,'after':after,'motion_requested':False,'motor_battery_disconnected_by_operator':True,
            'map_reset':False,'gains_or_speed_changed':False}
    (HERE/'verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print(json.dumps({'pwm_limit_both':100,'diags':len(diags),'safe_samples':len(safe),'zero_output':True,'map_preserved':True}),flush=True)
finally:node.destroy_node();rclpy.shutdown()
