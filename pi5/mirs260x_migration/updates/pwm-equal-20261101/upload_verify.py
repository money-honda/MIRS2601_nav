"""Upload equal-PWM firmware only with operator-confirmed battery removal."""
import argparse,fcntl,hashlib,importlib.util,json,os,subprocess,sys,time,urllib.request,zipfile
from pathlib import Path
ROOT=Path('/home/mirs2601/mirs260x_migration');HERE=Path(__file__).resolve().parent
p=argparse.ArgumentParser();p.add_argument('--motor-battery-disconnected',action='store_true',required=True);args=p.parse_args()
sys.path.insert(0,str(ROOT/'tools'))
import mirs_command as command
from live_view_recovery import stop_owned,command as proc_command
from reload_motion import wait_zero_output
spec=importlib.util.spec_from_file_location('verified_stop_checks',ROOT/'updates/robot-settings-1rad-20261031/apply_update.py')
checks=importlib.util.module_from_spec(spec);spec.loader.exec_module(checks)
guard_state=checks.scan_state
sha=lambda data:hashlib.sha256(data).hexdigest()
build=json.loads((HERE/'build-result.json').read_text());assert build['build_success'] and build['pwm_limit']==100
assert build['open_loop_gain_left']==build['open_loop_gain_right']==300.
baseline=json.loads((HERE/'firmware-baseline.json').read_text());fw=ROOT/'firmware/mirs_esp_pio';images=fw/'.pio/build/esp32dev'
for name,h in baseline.items():
    if name.startswith('firmware/mirs_esp_pio/') and name.split('firmware/mirs_esp_pio/')[1] in build['source_sha256']:continue
    assert sha((ROOT/name).read_bytes())==h,name
for name,h in build['source_sha256'].items():assert sha((fw/name).read_bytes())==h,name
assert sha((images/'firmware.bin').read_bytes())==build['firmware_sha256']
assert json.loads((ROOT/'tools/encoder_runtime.json').read_text())['use_encoders'] is False

def nav_state():
    with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=3) as f:return json.load(f)
def flash(logname):
    env=dict(os.environ,PLATFORMIO_CORE_DIR=str(ROOT/'tools/pio-core'))
    with (HERE/logname).open('w') as log:
        subprocess.run([str(ROOT/'tools/pio-env/bin/pio'),'run','-e','esp32dev','--jobs','1','-t','upload','--upload-port',str(port)],
                       cwd=fw,env=env,stdout=log,stderr=subprocess.STDOUT,check=True)
def verify_zero():
    import rclpy
    from std_msgs.msg import Float64MultiArray
    from geometry_msgs.msg import Twist
    rclpy.init();node=rclpy.create_node('turn_pwm_flash_idle_verification');diags=[];safe=[]
    subs=[node.create_subscription(Float64MultiArray,'/rc_debug',lambda m:diags.append((time.monotonic(),list(m.data))),10),
          node.create_subscription(Twist,'/cmd_vel_safe',lambda m:safe.append((time.monotonic(),m.linear.x,m.angular.z)),10)]
    try:
        begin=time.monotonic()
        while time.monotonic()-begin<20:
            rclpy.spin_once(node,timeout_sec=.05);now=time.monotonic()
            assert node.count_publishers('/cmd_vel')==0,'An unexpected motion command is active'
            assert all(v==w==0. for _,v,w in safe),'Safe output is nonzero'
            assert all(len(d)==13 and d[12]==0. and d[10]==d[11]==1. and all(d[i]==0. for i in (3,4,6,7,8,9)) for _,d in diags),'ESP mode/PWM initialization or zero output failed'
            if len(diags)>=20 and len(safe)>=30 and now-diags[-1][0]<.5 and now-safe[-1][0]<.5:
                return dict(zero_output=True,diag_samples=len(diags),safe_samples=len(safe),last_diag=diags[-1][1],raw_publishers=0)
        raise RuntimeError('Fresh zero output diagnostics unavailable after flash')
    finally:node.destroy_node();rclpy.shutdown()

report={'uploaded':False,'motor_battery_disconnected_by_operator':True,'motion_requested':False,'build':build}
with (ROOT/'logs/mirs-command.lock').open('a') as lock:
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    report['navigation_before']=nav_state()
    assert report['navigation_before']['active'] is False,'Stop navigation before uploading'
    wait_zero_output();report['guard_before']=guard_state()
    before={k:command.processes(exe) for k,exe in command.EXECUTABLES.items()};report['processes_before']=before
    assert len(before['nav'])==len(before['agent'])==1
    port=command.SERIAL/command.PORTS['agent'];assert port.exists()
    agent_args=proc_command(before['agent'][0]);assert str(port) in agent_args and Path(agent_args[0]).name=='micro_ros_agent'
    assert b'ROS_DOMAIN_ID=90' in (Path('/proc')/str(before['agent'][0])/'environ').read_bytes().split(b'\0')
    stop_owned(before['nav'][0],ROOT/'tools/pin_navigation.py',True)
    stopped_agent=False
    try:
        stop_owned(before['agent'][0],Path(agent_args[0]));stopped_agent=True
        try:
            flash('upload.log');report['uploaded']=True
            assert sha((images/'firmware.bin').read_bytes())==build['firmware_sha256']
        except Exception as error:
            report['error']=str(error)
            # Restore the exact old source/images, rebuild, and recover old firmware.
            with zipfile.ZipFile(build['backup']) as z:
                for name in build['source_sha256']:(fw/name).write_bytes(z.read('firmware/mirs_esp_pio/'+name))
                for name in z.namelist():
                    if name.startswith('flash-images/'):(images/Path(name).name).write_bytes(z.read(name))
            flash('rollback-upload.log');report['rollback']='Old firmware restored'
            raise
        finally:
            if stopped_agent:command.start('agent')
            command.start('nav')
        report.update(verify_zero());report['guard_after']=guard_state()
        report['navigation_after']=nav_state()
        assert report['navigation_after']['active'] is False and report['navigation_after']['motion_settings_match']
        for key in ('motion_settings_id','turn_settings_id','min_linear_speed_mps','max_linear_speed_mps',
                    'max_angular_speed_rad_s','obstacle_stop_enabled','encoder_enabled','provisional_distance_correction'):
            assert report['navigation_before'][key]==report['navigation_after'][key],key+' changed unexpectedly'
        after={k:command.processes(exe) for k,exe in command.EXECUTABLES.items()};report['processes_after']=after
        for kind in ('lidar','filter','map','guard'):assert before[kind]==after[kind],kind+' restarted unexpectedly'
        report['success']=True
    finally:
        (HERE/'upload-verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
        print('UPLOAD_RESULT',json.dumps(report,ensure_ascii=False),flush=True)
