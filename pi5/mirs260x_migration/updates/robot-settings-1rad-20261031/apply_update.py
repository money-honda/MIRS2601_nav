"""Apply the reviewed 1 rad/s settings and pending geometry/person changes."""
import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
import urllib.request
import zipfile

HERE=Path(__file__).resolve().parent
ROOT=Path('/home/mirs2601/mirs260x_migration')
FILES=('self_filter_model.py','self_filter_config.json','motion_settings.py','turn_settings.py',
       'camera_approach/local_approach_settings.py','camera_approach/visual_range.py')


def sha(data):return hashlib.sha256(data).hexdigest()


def atomic(path,data):
    temp=path.with_name('.'+path.name+'.settings1rad-'+str(os.getpid()))
    try:
        with temp.open('xb') as out:out.write(data);out.flush();os.fsync(out.fileno())
        os.chmod(temp,path.stat().st_mode&0o777)
        temp.replace(path)
    finally:
        if temp.exists():temp.unlink()


def nav_state():
    with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=3) as response:state=json.load(response)
    if state.get('active') is not False:raise RuntimeError('Stop navigation before applying')
    return state


def scan_state(expected_digest=None):
    import rclpy
    from std_msgs.msg import String
    rclpy.init();node=rclpy.create_node('settings1rad_read_only_check')
    guard=[];profile=[]
    subscriptions=[node.create_subscription(String,'/front_stop/status',lambda msg:guard.append((time.monotonic(),json.loads(msg.data))),10),
                   node.create_subscription(String,'/scan_self_filter/status',lambda msg:profile.append((time.monotonic(),json.loads(msg.data))),10)]
    started=time.monotonic()
    try:
        while time.monotonic()-started<8.:
            rclpy.spin_once(node,timeout_sec=.05)
            if node.count_publishers('/cmd_vel')!=0:raise RuntimeError('An active motion publisher exists')
            if guard and guard[-1][1].get('latched') is not False:
                raise RuntimeError('Existing abnormal-stop latch must be resolved before reload; no release performed')
            if len(guard)>=10 and len(profile)>=5:break
        now=time.monotonic()
        if len(guard)<10 or len(profile)<5 or now-guard[-1][0]>.5 or now-profile[-1][0]>.5:
            raise RuntimeError('Fresh guard and filter status required')
        for _,row in guard:
            age=row.get('scan_age_s')
            if not isinstance(age,(int,float)) or not math.isfinite(age) or not 0<=age<.5:
                raise RuntimeError('Fresh LiDAR scans required')
            if row.get('scan_reason') not in ('clear','front_obstacle'):raise RuntimeError('Healthy LiDAR scans required')
            if row.get('output_linear')!=0. or row.get('output_angular')!=0.:raise RuntimeError('Guard output is not zero')
        if profile[-1][1].get('reason')!='filtered':raise RuntimeError('Self-filter not healthy')
        if expected_digest is not None and profile[-1][1].get('profile_sha256')!=expected_digest:
            raise RuntimeError('Self-filter configuration was not reloaded')
        return {'guard':guard[-1][1],'filter':profile[-1][1],'raw_command_publishers':0}
    finally:node.destroy_node();rclpy.shutdown()


def main():
    if os.name!='posix' or not (ROOT/'tools').is_dir() or os.environ.get('ROS_DOMAIN_ID')!='90':
        raise RuntimeError('Run on the Pi from its configured ROS environment, domain 90')
    if os.environ.get('MIRS_SELF_FILTER_CONFIG'):raise RuntimeError('Custom self-filter profile needs separate review')
    manifest=json.loads((HERE/'manifest.json').read_text())
    candidates={name:(HERE/'candidate/tools'/name).read_bytes() for name in FILES}
    for name,data in candidates.items():
        if sha(data)!=manifest['files'][name]['after']:raise RuntimeError('Candidate changed: '+name)
    subprocess.run([sys.executable,'-m','unittest','discover','-s',str(HERE),'-p','test_*.py','-v'],check=True,timeout=30)
    sys.path.insert(0,str(ROOT/'tools'))
    from mirs_command import start,processes,EXECUTABLES
    from live_view_recovery import owns,stop_owned
    from reload_motion import wait_zero_output
    import fcntl
    report={'applied':False,'motion_requested':False,'release_requested':False,'map_reset':False}
    def stop_components():
        for kind in ('nav','guard','filter'):
            path=ROOT/'tools'/EXECUTABLES[kind]
            for pid in processes(EXECUTABLES[kind]):
                if not owns(pid,path,True):raise RuntimeError('Unowned process prevents reload: '+kind)
                stop_owned(pid,path,True)
    def start_components():
        # The process helper imports active_model. Evict the old cached profile
        # before it checks filtering for the newly started child processes.
        for name in ('self_filter_model','motion_settings','turn_settings','navigation_policy'):
            sys.modules.pop(name,None)
        for kind in ('filter','guard','nav'):start(kind)
    with (ROOT/'logs/mirs-command.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        originals={name:(ROOT/'tools'/name).read_bytes() for name in FILES}
        if all(sha(originals[name])==manifest['files'][name]['after'] for name in FILES):
            raise RuntimeError('Files already updated; inspect active processes before repeating')
        for name,data in originals.items():
            if sha(data) not in manifest['files'][name]['accepted_before']+[manifest['files'][name]['after']]:
                raise RuntimeError('Live baseline changed; inspect before applying: '+name)
        for name,digest in manifest['dependencies'].items():
            if sha((ROOT/'tools'/name).read_bytes())!=digest:raise RuntimeError('Live dependency changed: '+name)
        protected={name:sha((ROOT/'tools'/name).read_bytes()) for name in manifest['protected_files']}
        report['navigation_before']=nav_state()
        ids={kind:processes(EXECUTABLES[kind]) for kind in ('nav','guard','filter','lidar','map','agent')}
        for kind in ('nav','guard','filter'):
            if len(ids[kind])!=1 or not owns(ids[kind][0],ROOT/'tools'/EXECUTABLES[kind],True):
                raise RuntimeError('Expected one owned process: '+kind)
        for name in ('camera_lidar_navigation.py','visual_navigation.py','camera_navigation.py',
                     'visual_target_navigation.py','person_navigation.py','person_approach.py',
                     'run_person_approach.py','person_approach_demo.py'):
            if processes(name):raise RuntimeError('Another controller is running: '+name)
        wait_zero_output();report['scan_before']=scan_state();nav_state()
        (ROOT/'backups').mkdir(exist_ok=True)
        backup=ROOT/'backups'/('before-robot-settings-1rad-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'.zip')
        with zipfile.ZipFile(backup,'x',zipfile.ZIP_DEFLATED) as archive:
            for name,data in originals.items():archive.writestr('tools/'+name,data)
            archive.writestr('state.json',json.dumps(report))
        report['backup']=str(backup)
        changed=[];restart_begun=False
        try:
            # Recheck immediately before stopping the three consumers.
            wait_zero_output();scan_state();nav_state()
            stop_components()
            for name,data in candidates.items():
                if originals[name]!=data:atomic(ROOT/'tools'/name,data);changed.append(name)
            restart_begun=True
            start_components()
            wait_zero_output()
            config=json.loads(candidates['self_filter_config.json'])
            digest=sha(json.dumps(config,sort_keys=True,separators=(',',':')).encode())
            report['scan_after']=scan_state(digest)
            report['navigation_after']=nav_state()
            after=report['navigation_after'];before=report['navigation_before']
            for key in ('policy_version','obstacle_stop_enabled','encoder_enabled'):
                if after.get(key)!=before.get(key):raise RuntimeError('Unexpected state change: '+key)
            if after.get('motion_settings_match') is not True:raise RuntimeError('Guard/navigation settings mismatch')
            expected=manifest['expected']
            for key in ('motion_settings_id','turn_settings_id','max_angular_speed_rad_s','min_turn_angular_speed_rad_s',
                        'coarse_estimated_turn_deg_s','turn_rate_calibrated'):
                if after.get(key)!=expected[key]:raise RuntimeError('Updated setting not active: '+key)
            if report['scan_after']['guard'].get('motion_settings_id')!=expected['motion_settings_id']:
                raise RuntimeError('Guard did not load the new speed settings')
            # Validate the installed camera parameters without starting a node.
            code="from local_approach_settings import ApproachSettings; from visual_range import VisualTarget; s=ApproachSettings(); assert s.angular_rps==1.0 and s.stop_distance_m==1.0; VisualTarget(None,s.reference_distance_m,s.stop_distance_m); print('Person alignment: 1 rad/s, stop: 1 m')"
            subprocess.run([sys.executable,'-c',code],cwd=ROOT/'tools/camera_approach',check=True,timeout=10)
            for name,digest in protected.items():
                if sha((ROOT/'tools'/name).read_bytes())!=digest:raise RuntimeError('Unrelated file changed: '+name)
            for kind in ('lidar','map','agent'):
                if processes(EXECUTABLES[kind])!=ids[kind]:raise RuntimeError('Unrelated process changed: '+kind)
            report.update(applied=True,angular_speed_rad_s=1.0,post_radius_m=.04,person_stop_distance_m=1.,
                          speed_calibrated=False,files={name:sha((ROOT/'tools'/name).read_bytes()) for name in FILES})
        except Exception as error:
            report['error']=str(error)
            # Once a new guard may have started, keep its latch and files.
            # Never clear a newly latched guard as part of automatic rollback.
            try:
                if restart_begun:
                    for pid in processes(EXECUTABLES['nav']):
                        path=ROOT/'tools'/EXECUTABLES['nav']
                        if not owns(pid,path,True):raise RuntimeError('Unowned navigation process')
                        stop_owned(pid,path,True)
                    report['failure_state']='Navigation stopped; updated files and guard/filter retained for inspection. Guard not reset.'
                else:
                    stop_components()
                    for name in changed:
                        if sha((ROOT/'tools'/name).read_bytes())!=sha(candidates[name]):
                            raise RuntimeError('Concurrent change prevents rollback: '+name)
                        atomic(ROOT/'tools'/name,originals[name])
                    report['rollback']='Original files restored; filter/guard/navigation left stopped. Inspect before restarting.'
            except Exception as rollback_error:report['rollback_error']=str(rollback_error)
            raise
        finally:
            (HERE/'apply-result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
            print(json.dumps(report,ensure_ascii=False),flush=True)


if __name__=='__main__':main()
