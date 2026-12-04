"""Flash the verified app first, then install its matching navigation profile.

Requires fresh operator confirmation of motor battery disconnection. No motion,
fault release, map reset, or restart of guard/SLAM/LiDAR/Web is performed.
"""
import argparse
import datetime
import fcntl
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import urllib.request
import zipfile

ROOT=Path('/home/mirs2601/mirs260x_migration')
HERE=Path(__file__).resolve().parent
FW=ROOT/'firmware/mirs_esp_pio'
IMAGES=FW/'.pio/build/esp32dev'
NEW_IMAGES=HERE/'build-project/.pio/build/esp32dev'


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def atomic(path,data):
    temp=path.with_name('.'+path.name+'.remaining-turn-'+str(os.getpid()))
    try:
        with temp.open('xb') as out:out.write(data);out.flush();os.fsync(out.fileno())
        temp.chmod(path.stat().st_mode&0o777 if path.exists() else 0o644)
        os.replace(temp,path)
    finally:
        if temp.exists():temp.unlink()


def nav_state():
    with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=3) as f:d=json.load(f)
    assert d.get('active') is False,'Navigation is active'
    return d


def verify_idle():
    import rclpy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Float64MultiArray,String
    rclpy.init();n=rclpy.create_node('remaining_turn_readonly_idle_check')
    diag=[];safe=[];guard=[]
    subscriptions=[
        n.create_subscription(Float64MultiArray,'/rc_debug',lambda m:diag.append((time.monotonic(),list(m.data))),10),
        n.create_subscription(Twist,'/cmd_vel_safe',lambda m:safe.append((time.monotonic(),m.linear.x,m.angular.z)),10),
        n.create_subscription(String,'/front_stop/status',lambda m:guard.append((time.monotonic(),json.loads(m.data))),10)]
    try:
        began=time.monotonic()
        while time.monotonic()-began<20:
            rclpy.spin_once(n,timeout_sec=.05);now=time.monotonic()
            assert n.count_publishers('/cmd_vel')==0,'Unexpected velocity publisher'
            assert all(v==w==0. for _,v,w in safe),'Safe output is nonzero'
            assert all(len(d)>=13 and d[5]==d[10]==d[11]==1 and d[12]==0 and
                       all(d[i]==0 for i in (3,4,6,7,8,9)) for _,d in diag),'ESP output/mode mismatch'
            assert all(g.get('latched') is False and g.get('output_linear')==g.get('output_angular')==0
                       for _,g in guard),'Guard is latched or output is nonzero'
            if (len(diag)>=20 and len(safe)>=20 and len(guard)>=10 and
                    all(now-a[-1][0]<.5 for a in (diag,safe,guard))):
                return {'diag_samples':len(diag),'safe_samples':len(safe),'guard_samples':len(guard),
                        'raw_command_publishers':0,'zero_output':True,'last_guard':guard[-1][1]}
        raise RuntimeError('Fresh idle diagnostics unavailable')
    finally:n.destroy_node();rclpy.shutdown()


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--motor-battery-disconnected',action='store_true',required=True)
    p.parse_args()
    assert os.name=='posix' and os.environ.get('ROS_DOMAIN_ID')=='90'
    assert json.loads((ROOT/'tools/encoder_runtime.json').read_text())['use_encoders'] is False
    manifest=json.loads((HERE/'manifest.json').read_text())
    build=json.loads((HERE/'pi-verification.json').read_text())
    assert build['passed'] and build['firmware_host_test'] and build['python_tests']==9
    assert sha(NEW_IMAGES/'firmware.bin')==build['firmware_binary_sha256']
    # An app-only update is allowed only with identical bootloader/partitions.
    for name in ('bootloader.bin','partitions.bin'):
        assert sha(NEW_IMAGES/name)==sha(IMAGES/name),'Boot/partition changed: '+name
    for name,h in manifest['candidate'].items():assert sha(HERE/'candidate'/name)==h,name
    expected=json.loads(subprocess.check_output([sys.executable,'-c',
        "import sys,json;sys.path.insert(0,sys.argv[1]);from turn_settings import TURN_SETTINGS_ID;print(json.dumps(TURN_SETTINGS_ID))",
        str(HERE/'candidate/tools')],text=True))
    sys.path.insert(0,str(ROOT/'tools'))
    import mirs_command as command
    from live_view_recovery import stop_owned,command as proc_command
    files=list(manifest['candidate'])
    protected_names=['tools/pin_navigation.py','tools/virtual_walls.py','tools/pin_nav_core.py','tools/motion_settings.py',
        'tools/navigation_policy.py','tools/encoder_runtime.json','tools/stopped_mapping_core.py',
        'tools/stopped_mapping_settings.py','tools/lidar_reference_frame.py','tools/continuous_drive_settings.py',
        'tools/timed_rotation.py','tools/map_web/live-map.html','tools/map_web/virtual_wall_ui.js',
        'tools/map_web/pi_map_web.py','tools/map_web/share_live_map.py','tools/virtual_walls.json']
    report={'applied':False,'motor_battery_disconnected_by_operator':True,'motion_requested':False,
            'fault_release_requested':False,'map_reset':False,'firmware_uploaded':False}
    with (ROOT/'logs/mirs-command.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        for name,h in manifest['base'].items():assert sha(ROOT/name)==h,'Source changed: '+name
        originals={name:(ROOT/name).read_bytes() for name in files}
        protected={name:sha(ROOT/name) for name in protected_names if (ROOT/name).exists()}
        before=nav_state();report['before']=before;report['idle_before']=verify_idle()
        ids={kind:command.processes(exe) for kind,exe in command.EXECUTABLES.items()}
        extra={name:command.processes(name) for name in ('lidar_reference_frame.py','live_map_http.py','pi_map_web.py')}
        assert len(ids['nav'])==len(ids['agent'])==1
        port=command.SERIAL/command.PORTS['agent'];assert port.exists()
        agent_args=proc_command(ids['agent'][0])
        assert str(port) in agent_args and Path(agent_args[0]).name=='micro_ros_agent'
        old_images={p.name:p.read_bytes() for p in IMAGES.iterdir() if p.is_file() and p.name in
                    ('firmware.bin','firmware.factory.bin','firmware.elf','bootloader.bin','partitions.bin')}
        backup=ROOT/'backups'/('before-remaining-turn-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S')+'.zip')
        with zipfile.ZipFile(backup,'x',zipfile.ZIP_DEFLATED) as z:
            for name,data in originals.items():z.writestr(name,data)
            for name,data in old_images.items():z.writestr('flash-images/'+name,data)
            z.writestr('state.json',json.dumps(before))
        report['backup']=str(backup)
        restore=HERE/'previous-app.bin';restore.write_bytes(old_images['firmware.bin'])
        tool=[str(ROOT/'tools/pio-core/penv/bin/python'),'-m','esptool',
              '--chip','esp32','--port',str(port),'--baud','115200']
        def esptool(action,image,logname):
            with (HERE/logname).open('w') as log:
                subprocess.run(tool+[action,'0x10000',str(image)],cwd=ROOT,stdin=subprocess.DEVNULL,
                               stdout=log,stderr=subprocess.STDOUT,check=True,timeout=180)
        stopped_agent=False;changed=[];flash_attempted=False
        stop_owned(ids['nav'][0],ROOT/'tools/pin_navigation.py',True)
        try:
            stop_owned(ids['agent'][0],Path(agent_args[0]));stopped_agent=True
            # Confirm the backup really matches the firmware currently in flash.
            esptool('verify-flash',restore,'verify-previous-app.log')
            for name,h in manifest['base'].items():assert sha(ROOT/name)==h,'Concurrent edit: '+name
            flash_attempted=True
            esptool('write-flash',NEW_IMAGES/'firmware.bin','upload.log')
            esptool('verify-flash',NEW_IMAGES/'firmware.bin','verify-new-app.log')
            report['firmware_uploaded']=True
            for name in files:
                assert sha(ROOT/name)==manifest['base'][name],'Concurrent edit: '+name
                atomic(ROOT/name,(HERE/'candidate'/name).read_bytes());changed.append(name)
            for name in ('firmware.bin','firmware.factory.bin','firmware.elf'):
                if (NEW_IMAGES/name).exists():atomic(IMAGES/name,(NEW_IMAGES/name).read_bytes())
            command.start('agent');stopped_agent=False
            command.start('nav')
            report['idle_after']=verify_idle();after=nav_state()
            assert after['turn_settings_id']==expected and after['slow_turn_angular_speed_rad_s']==.4
            assert after['provisional_distance_correction']['arrival_radius_m']==.12
            for key in ('encoder_enabled','obstacle_stop_enabled','motion_settings_id','mapping_settings_id',
                        'drive_settings_id','max_linear_speed_mps','min_linear_speed_mps','max_angular_speed_rad_s'):
                assert after[key]==before[key],key
            for name,h in protected.items():assert sha(ROOT/name)==h,'Other work changed: '+name
            for kind in ('guard','lidar','filter','map'):
                assert command.processes(command.EXECUTABLES[kind])==ids[kind],kind+' restarted'
            for name,pids in extra.items():assert command.processes(name)==pids,name+' restarted'
            report.update(applied=True,after=after,firmware_sha256=sha(NEW_IMAGES/'firmware.bin'),
                          protected_source_hashes=protected,other_processes_unchanged=True,
                          source_hashes={n:sha(ROOT/n) for n in files})
        except BaseException as error:
            report['error']=str(error)
            # Roll back only our own exact candidate bytes, never a teammate edit.
            try:
                for pid in command.processes(command.EXECUTABLES['nav']):
                    stop_owned(pid,ROOT/'tools/pin_navigation.py',True)
                for pid in command.processes(command.EXECUTABLES['agent']):
                    stop_owned(pid,Path(proc_command(pid)[0]))
                stopped_agent=True
                for name in changed:
                    assert sha(ROOT/name)==manifest['candidate'][name],'Concurrent edit prevents rollback: '+name
                    atomic(ROOT/name,originals[name])
                if flash_attempted:
                    esptool('write-flash',restore,'rollback-upload.log')
                    esptool('verify-flash',restore,'rollback-verify.log')
                for name,data in old_images.items():atomic(IMAGES/name,data)
                command.start('agent');stopped_agent=False
                command.start('nav');report['rolled_back']=True
            except BaseException as rollback_error:
                report['rollback_error']=str(rollback_error)
                report['failure_state']='Inspect before restart; no fault release requested'
            raise
        finally:
            (HERE/'deployment.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print(json.dumps({k:report[k] for k in ('applied','backup','firmware_sha256','other_processes_unchanged')},ensure_ascii=False))


if __name__=='__main__':main()
