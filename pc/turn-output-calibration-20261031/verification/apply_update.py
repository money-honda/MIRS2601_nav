"""Apply staged turning at verified rest, preserving existing motion settings."""
import datetime,hashlib,json,os,subprocess,sys,time,urllib.request,zipfile
from pathlib import Path

FILES=('navigation_policy.py','pin_navigation.py','staged_turn.py','turn_settings.py')
PACKAGE=Path(__file__).resolve().parent
ROBOT=Path('/home/mirs2601/mirs260x_migration')
sha=lambda data:hashlib.sha256(data).hexdigest()
def atomic(path,data):
    temp=path.with_name('.'+path.name+'.goal-limits-'+str(os.getpid()))
    try:
        with temp.open('xb') as f:f.write(data);f.flush();os.fsync(f.fileno())
        os.chmod(temp,(path.stat().st_mode & 0o777) if path.exists() else 0o644);temp.replace(path)
    finally:
        if temp.exists():temp.unlink()
def nav_state():
    with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=3) as f:s=json.load(f)
    if s.get('active') is not False:raise RuntimeError('Navigation must be stopped before applying')
    return s
def guard_state():
    import rclpy
    from std_msgs.msg import String
    rclpy.init();node=rclpy.create_node('goal_limit_guard_check');samples=[]
    sub=node.create_subscription(String,'/front_stop/status',lambda m:samples.append((time.monotonic(),json.loads(m.data))),10)
    begin=time.monotonic()
    try:
        while time.monotonic()-begin<8.:
            rclpy.spin_once(node,timeout_sec=.05)
            if node.count_publishers('/cmd_vel')!=0:raise RuntimeError('An active motion publisher exists')
            if len(samples)>=10:break
        if len(samples)<10 or time.monotonic()-samples[-1][0]>.5:raise RuntimeError('Guard status is not fresh')
        if any(s['latched'] for _,s in samples):raise RuntimeError('Existing stop latch must be preserved; update aborted')
        if any(s['scan_age_s']>.5 or s['scan_reason'] not in ('clear','front_obstacle') for _,s in samples):
            raise RuntimeError('Fresh valid scans required before reload')
        if any(s['output_linear']!=0. or s['output_angular']!=0. for _,s in samples):raise RuntimeError('Guard output is nonzero')
        return {'last':samples[-1][1],'samples':len(samples),'raw_command_publishers':0,'nonzero_outputs':0}
    finally:node.destroy_node();rclpy.shutdown()

def main():
    manifest=json.loads((PACKAGE/'manifest.json').read_text())
    assert set(manifest['files'])==set(FILES)
    for name in FILES:
        data=(PACKAGE/'candidate/tools'/name).read_bytes()
        assert sha(data)==manifest['files'][name]['after'];compile(data,name,'exec')
    for test in ('test_staged_turn.py','test_goal_limits.py','test_distance_settings.py'):
        r=subprocess.run([sys.executable,str(PACKAGE/test)],capture_output=True,text=True,timeout=30)
        (PACKAGE/(test+'.log')).write_text(r.stdout+r.stderr)
        if r.returncode:raise RuntimeError('Regression tests failed: '+test)
    for stop,enc in [('off','off'),('on','off'),('off','on'),('on','on')]:
        s=json.loads((PACKAGE/f'ros-preview-{stop}-{enc}.json').read_text())
        assert s.get('success') and s.get('final_zero') and s['domain']==119 and s['goal_started'] is False
    for case in ('left','right','stale_pose','scan_loss','heartbeat_loss','pose_shift','no_motion','obstacle','disabled','delayed_pose'):
        s=json.loads((PACKAGE/('ros-turn-'+case+'.json')).read_text())
        assert s.get('success') and s.get('final_zero') and s['domain']==119 and s['real_robot_goal_started'] is False
    upload=json.loads((PACKAGE/'upload-verification.json').read_text())
    assert upload['uploaded'] and upload['zero_output'] and upload['motor_battery_disconnected_by_operator']
    import fcntl
    sys.path.insert(0,str(ROBOT/'tools'))
    import importlib
    import reload_motion as reloader
    wait_zero_output=reloader.wait_zero_output
    from mirs_command import start,processes
    report={'motion_requested':False,'files':manifest['files']};changed=[]
    with (ROBOT/'logs/mirs-command.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        report['navigation_before']=nav_state()
        original={name:(ROBOT/'tools'/name).read_bytes() if (ROBOT/'tools'/name).exists() else None for name in FILES}
        for name,data in original.items():
            if (sha(data) if data is not None else None)!=manifest['files'][name]['before']:raise RuntimeError('Live file changed: '+name)
        for name,digest in manifest['unchanged'].items():
            if sha((ROBOT/'tools'/name).read_bytes())!=digest:raise RuntimeError('Dependency/settings changed: '+name)
        for name in ('camera_lidar_navigation.py','visual_target_navigation.py','person_navigation.py','person_approach.py'):
            if processes(name):raise RuntimeError('Another controller must be stopped before reload: '+name)
        wait_zero_output();report['guard_before']=guard_state()
        backup=ROBOT/'backups'/('before-turn-output-calibration-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'.zip')
        with zipfile.ZipFile(backup,'x',zipfile.ZIP_DEFLATED) as z:
            for name,data in original.items():
                if data is not None:z.writestr('tools/'+name,data)
            z.writestr('state.json',json.dumps(report,ensure_ascii=False))
        report['backup']=str(backup);print('BACKUP_SAVED',backup,flush=True)
        try:
            for name in FILES:
                atomic(ROBOT/'tools'/name,(PACKAGE/'candidate/tools'/name).read_bytes());changed.append(name)
            importlib.reload(reloader);reloader.reload_motion(ROBOT,start,processes)
            state=nav_state();report['navigation_after']=state
            assert state['policy_version']==17 and state['motion_settings_match']
            for name in ('motion_settings_id','obstacle_stop_enabled','encoder_enabled'):
                assert state[name]==report['navigation_before'][name],name+' changed unexpectedly'
            expected=20. if not state['obstacle_stop_enabled'] else 25. if state['encoder_enabled'] else 1.
            assert state['max_goal_distance_m']==expected
            wait_zero_output();report['guard_after']=guard_state()
            assert report['guard_after']['last']['policy_version']==17
            assert state['staged_turn_enabled'] is True and state['turn_phase']=='idle'
            assert state['turn_rate_calibrated'] is False and abs(state['coarse_estimated_turn_deg_s']-28.64788975654116)<1e-8
            assert state['provisional_distance_correction']==report['navigation_before']['provisional_distance_correction']
            report['success']=True
        except Exception as error:
            report['error']=str(error)
            for name in changed:
                if sha((ROBOT/'tools'/name).read_bytes())!=manifest['files'][name]['after']:
                    raise RuntimeError('Concurrent change prevents rollback: '+name) from error
            for name in changed:
                if original[name] is None:
                    target=ROBOT/'tools'/name
                    assert target.parent==ROBOT/'tools' and name in ('staged_turn.py','turn_settings.py')
                    target.unlink()
                else:atomic(ROBOT/'tools'/name,original[name])
            for name in ('navigation_policy','pin_nav_core','pin_navigation','distance_settings','turn_settings','staged_turn'):sys.modules.pop(name,None)
            try:
                if not processes('front_obstacle_stop.py'):start('guard')
                if not processes('pin_navigation.py'):start('nav')
                importlib.reload(reloader);reloader.reload_motion(ROBOT,start,processes);report['rollback']='Original files restored and reloaded'
            except Exception as rollback_error:report['rollback_error']=str(rollback_error)
            raise
        finally:
            (PACKAGE/'apply-result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
            print('RESULT',json.dumps(report,ensure_ascii=False),flush=True)
if __name__=='__main__':main()
