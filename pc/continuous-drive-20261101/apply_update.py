"""Install continuous drive while stopped; preserve the live map and odometry."""
import collections,datetime,fcntl,hashlib,json,os,subprocess,sys,time,urllib.request,zipfile
from pathlib import Path
HERE=Path(__file__).resolve().parent;ROOT=Path('/home/mirs2601/mirs260x_migration')
OLD_NAV='529d4a54e76294923a596ef4a3d387bd23de497aae5992a2a8b38531eb24ffa4'
FILES=('pin_navigation.py','continuous_drive_settings.py')
def sha(data):return hashlib.sha256(data).hexdigest()
def state():return json.load(urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=2))
def stopped_guard_status():
    # A file-only navigation reload must preserve the guard and verify zero.
    # Sparse live returns are recorded, not used to roll back unrelated code.
    # The navigation/guard's runtime insufficient_scan stop stays unchanged.
    import rclpy
    from std_msgs.msg import String
    rclpy.init();node=rclpy.create_node('continuous_reload_read_only_guard');rows=[]
    node.create_subscription(String,'/front_stop/status',lambda m:rows.append((time.monotonic(),json.loads(m.data))),10)
    begin=time.monotonic()
    try:
        while time.monotonic()-begin<8:
            rclpy.spin_once(node,timeout_sec=.05)
            if len(rows)>=20 and time.monotonic()-rows[-1][0]<.5:break
        assert len(rows)>=10 and time.monotonic()-rows[-1][0]<.5,'Fresh guard status required'
        assert node.count_publishers('/cmd_vel')==0,'Unexpected motion publisher'
        for _,r in rows:
            assert r.get('latched') is False and r.get('output_linear')==0 and r.get('output_angular')==0
            assert 0<=r.get('scan_age_s',999)<.5,'LiDAR is not providing fresh scans'
            assert r.get('scan_reason') in ('clear','front_obstacle','insufficient_scan'),r.get('scan_reason')
        return {'last':rows[-1][1],'scan_reasons':dict(collections.Counter(r['scan_reason'] for _,r in rows))}
    finally:node.destroy_node();rclpy.shutdown()
def atomic(path,data):
    temp=path.with_name('.'+path.name+'.continuous-'+str(os.getpid()))
    try:
        with temp.open('xb') as out:out.write(data);out.flush();os.fsync(out.fileno())
        os.chmod(temp,path.stat().st_mode&0o777 if path.exists() else 0o644);temp.replace(path)
    finally:
        if temp.exists():temp.unlink()
def main():
    assert os.name=='posix' and os.environ.get('ROS_DOMAIN_ID')=='90'
    subprocess.run([sys.executable,str(HERE/'test_continuous_drive.py')],check=True,timeout=30)
    assert json.loads((HERE/'ros-navigation-verification/result.json').read_text()).get('continuous_for_over_8_seconds') is True
    sys.path.insert(0,str(ROOT/'tools'))
    from mirs_command import start,processes,EXECUTABLES
    from live_view_recovery import owns,stop_owned
    from reload_motion import wait_zero_output
    manifest=json.loads((HERE/'manifest.json').read_text())
    data={name:(HERE/'candidate/tools'/name).read_bytes() for name in FILES}
    for name,content in data.items():assert sha(content)==manifest['files'][name],name
    nav=ROOT/'tools/pin_navigation.py';settings=ROOT/'tools/continuous_drive_settings.py'
    with (ROOT/'logs/mirs-command.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        assert sha(nav.read_bytes())==OLD_NAV,'Navigation source changed'
        assert not settings.exists(),'Continuous-drive settings already exist'
        before=state();assert before['active'] is False and before['obstacle_stop_enabled'] is False
        ids={kind:processes(EXECUTABLES[kind]) for kind in ('nav','guard','lidar','filter','map','agent')}
        ids['reference']=processes('lidar_reference_frame.py')
        assert len(ids['nav'])==1 and owns(ids['nav'][0],nav,True)
        protected_names=('motion_settings.py','turn_settings.py','timed_rotation.py','distance_settings.py',
                         'stopped_mapping_settings.py','stopped_mapping_core.py','lidar_reference_frame.py',
                         'self_filter_config.json','encoder_runtime.json','dynamic_map.py')
        protected={name:sha((ROOT/'tools'/name).read_bytes()) for name in protected_names}
        wait_zero_output();guard_before=stopped_guard_status();assert state()['active'] is False
        original=nav.read_bytes()
        backup=ROOT/'backups'/('before-continuous-drive-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'.zip')
        with zipfile.ZipFile(backup,'x',zipfile.ZIP_DEFLATED) as z:
            z.writestr('tools/pin_navigation.py',original);z.writestr('state.json',json.dumps(before))
            z.writestr('new-files.json',json.dumps(['tools/continuous_drive_settings.py']))
        stop_owned(ids['nav'][0],nav,True)
        try:
            for name,content in data.items():atomic(ROOT/'tools'/name,content)
            start('nav');deadline=time.monotonic()+12
            while time.monotonic()<deadline:
                try:
                    after=state()
                    if (after.get('active') is False and after.get('continuous_linear_drive') is True and
                            after.get('map_fresh') and after.get('pose') is not None and
                            after.get('mapping_pause',{}).get('outputs_fresh')):break
                except OSError:pass
                time.sleep(.2)
            else:raise RuntimeError('Updated navigation did not become ready')
            wait_zero_output();guard_after=stopped_guard_status()
            for name,digest in protected.items():assert sha((ROOT/'tools'/name).read_bytes())==digest,name
            for kind in ('guard','lidar','filter','map','agent'):assert processes(EXECUTABLES[kind])==ids[kind],kind
            assert processes('lidar_reference_frame.py')==ids['reference']
            for key in ('motion_settings_id','turn_settings_id','mapping_settings_id','obstacle_stop_enabled','encoder_enabled'):
                assert after[key]==before[key],key
            report={'applied':True,'motion_requested':False,'map_restarted':False,'guard_restarted':False,
                    'reference_restarted':False,'backup':str(backup),'before':before,'after':after,
                    'changed_files':['tools/'+name for name in FILES],'protected':protected,
                    'guard_before':guard_before,'guard_after':guard_after}
            (HERE/'deployment.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
            print('CONTINUOUS_DRIVE_APPLIED',json.dumps({'backup':str(backup),'continuous_linear_drive':after['continuous_linear_drive'],
                  'drive_settings_id':after['drive_settings_id'],'pose':after['pose'],'zero_verified':True,
                  'obstacle_stop_enabled':after['obstacle_stop_enabled'],'map_restarted':False}),flush=True)
        except BaseException:
            for pid in processes(EXECUTABLES['nav']):
                if owns(pid,nav,True):stop_owned(pid,nav,True)
            atomic(nav,original)
            if settings.exists():settings.unlink()
            start('nav');raise
if __name__=='__main__':main()
