"""Apply the reviewed timing correction on the Pi while stopped; no motion."""
import argparse,datetime,fcntl,hashlib,importlib.util,json,os,subprocess,sys,time,urllib.request,zipfile
from pathlib import Path
HERE=Path(__file__).resolve().parent
ROOT=Path('/home/mirs2601/mirs260x_migration')
OLD_MODULE='e4ae200cf5ba9f38736aeff20039f210fb13b8babb226361253da40d7a2f2500'
NAV_SOURCE='0d574d609b96656c04b2acdf75e210c6d7364a7485042cc652d47cbdb13d96b9'
PWM_HEADER='c5bdc04f3ba62508e4c247507ec53444da895bffc8ef08ef245bc6b2d255e1d4'
def sha(data):return hashlib.sha256(data).hexdigest()
def state():return json.load(urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=2))
def atomic(target,data):
    temp=target.with_name('.'+target.name+'.timing-'+str(os.getpid()))
    try:
        with temp.open('xb') as out:out.write(data);out.flush();os.fsync(out.fileno())
        os.chmod(temp,target.stat().st_mode&0o777);temp.replace(target)
    finally:
        if temp.exists():temp.unlink()
def offline_update(data):
    """Bench Pi, no devices or robot services: write files without starting ROS."""
    from mirs_command import processes,EXECUTABLES,PORTS,SERIAL
    target=ROOT/'tools/timed_rotation.py';nav=ROOT/'tools/pin_navigation.py'
    def disconnected():
        ids={name:processes(exe) for name,exe in EXECUTABLES.items()}
        for exe in ('odometry_publisher','lidar_reference_frame.py','static_transform_publisher',
                    'camera_lidar_navigation.py','visual_navigation.py','person_navigation.py'):
            ids[exe]=processes(exe)
        assert not any(ids.values()),'Robot services must remain stopped for offline update'
        assert not any((SERIAL/name).exists() for name in PORTS.values()),'Robot serial devices are connected'
        return ids
    with (ROOT/'logs/mirs-command.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        ids=disconnected();original=target.read_bytes()
        assert sha(original)==OLD_MODULE,'Live timing changed'
        assert sha(nav.read_bytes())==NAV_SOURCE,'Live gateway changed'
        assert sha((ROOT/'firmware/mirs_esp_pio/include/open_loop_control.hpp').read_bytes())==PWM_HEADER,'PWM settings changed'
        protected={name:sha((ROOT/'tools'/name).read_bytes()) for name in
                   ('pin_navigation.py','motion_settings.py','turn_settings.py','distance_settings.py','self_filter_config.json')}
        backup=ROOT/'backups'/('before-right-turn-timing-offline-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'.zip')
        with zipfile.ZipFile(backup,'x',zipfile.ZIP_DEFLATED) as out:
            out.writestr('tools/timed_rotation.py',original);out.writestr('processes.json',json.dumps(ids))
        try:
            disconnected();atomic(target,data)
            subprocess.run([sys.executable,'-c',
                'from timed_rotation import TimedRotation; r=TimedRotation(-360,1.); assert abs(r.duration-6.456139750779766)<1e-10; assert r.angular==-1.; assert TimedRotation(360,1.).duration<6.284; print(r.status(0.))'],
                cwd=ROOT/'tools',check=True,timeout=10)
            assert sha(target.read_bytes())==sha(data)
            for name,digest in protected.items():assert sha((ROOT/'tools'/name).read_bytes())==digest,name
            after=disconnected()
            report={'applied':True,'offline':True,'motion_started':False,'robot_services_started':False,
                    'runtime_output_verified':False,'robot_serial_devices_connected':False,'backup':str(backup),
                    'changed_files':['tools/timed_rotation.py'],'duration_s':6.456139750779766,
                    'basis_degrees':[343.,344.,374.,353.,351.],'candidate_sha256':sha(data),'processes_after':after}
            (HERE/'deployment.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
            print('Offline timing update applied. Robot services remain stopped.',flush=True)
        except BaseException:
            atomic(target,original);raise
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--offline-no-devices',action='store_true');args=parser.parse_args()
    assert os.name=='posix' and os.environ.get('ROS_DOMAIN_ID')=='90'
    subprocess.run([sys.executable,str(HERE/'test_timing.py')],check=True,timeout=20)
    manifest=json.loads((HERE/'manifest.json').read_text())
    data=(HERE/'candidate/tools/timed_rotation.py').read_bytes()
    assert sha(data)==manifest['candidate_sha256']
    target=ROOT/'tools/timed_rotation.py';nav=ROOT/'tools/pin_navigation.py'
    sys.path.insert(0,str(ROOT/'tools'))
    if args.offline_no_devices:
        offline_update(data);return
    from mirs_command import start,processes,EXECUTABLES
    from live_view_recovery import owns,stop_owned
    from reload_motion import wait_zero_output
    spec=importlib.util.spec_from_file_location('baseline',ROOT/'updates/robot-settings-1rad-20261031/apply_update.py')
    baseline=importlib.util.module_from_spec(spec);spec.loader.exec_module(baseline)
    with (ROOT/'logs/mirs-command.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        original=target.read_bytes();assert sha(original)==OLD_MODULE,'Live timing changed'
        assert sha(nav.read_bytes())==NAV_SOURCE,'Live gateway changed'
        assert sha((ROOT/'firmware/mirs_esp_pio/include/open_loop_control.hpp').read_bytes())==PWM_HEADER,'PWM settings changed'
        before=state();assert before['active'] is False and before['encoder_enabled'] is False
        assert before['max_angular_speed_rad_s']==1.
        ids={kind:processes(EXECUTABLES[kind]) for kind in ('nav','guard','lidar','filter','map','agent')}
        assert len(ids['nav'])==1 and owns(ids['nav'][0],nav,True)
        protected={name:sha((ROOT/'tools'/name).read_bytes()) for name in
                   ('pin_navigation.py','motion_settings.py','turn_settings.py','distance_settings.py','self_filter_config.json')}
        wait_zero_output();baseline.scan_state();assert state()['active'] is False
        backup=ROOT/'backups'/('before-right-turn-timing-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'.zip')
        with zipfile.ZipFile(backup,'x',zipfile.ZIP_DEFLATED) as out:
            out.writestr('tools/timed_rotation.py',original);out.writestr('state.json',json.dumps(before))
        stop_owned(ids['nav'][0],nav,True)
        try:
            atomic(target,data);start('nav');deadline=time.monotonic()+12
            while time.monotonic()<deadline:
                try:
                    after=state()
                    if after.get('active') is False and after.get('guard_fresh'):break
                except OSError:pass
                time.sleep(.2)
            else:raise RuntimeError('Updated navigation did not become ready')
            # Check the installed module without opening a publisher or starting a plan.
            subprocess.run([sys.executable,'-c',
                'from timed_rotation import TimedRotation; r=TimedRotation(-360,1.); assert abs(r.duration-6.456139750779766)<1e-10; assert r.angular==-1.; print(r.status(0.))'],
                cwd=ROOT/'tools',check=True,timeout=10)
            wait_zero_output();baseline.scan_state()
            for name,digest in protected.items():assert sha((ROOT/'tools'/name).read_bytes())==digest,name
            for kind in ('guard','lidar','filter','map','agent'):assert processes(EXECUTABLES[kind])==ids[kind],kind
            for key in ('motion_settings_id','turn_settings_id','encoder_enabled','obstacle_stop_enabled'):
                assert after[key]==before[key],key
            report={'applied':True,'motion_started':False,'backup':str(backup),'duration_s':6.456139750779766,
                    'basis_degrees':[343.,344.,374.,353.,351.],'before':before,'after':after}
            (HERE/'deployment.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
            print('Timing update applied while stopped. No rotation started.',flush=True)
        except BaseException:
            for pid in processes(EXECUTABLES['nav']):
                if owns(pid,nav,True):stop_owned(pid,nav,True)
            atomic(target,original);start('nav');raise
if __name__=='__main__':main()
