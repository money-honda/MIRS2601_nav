"""Apply a provisional measured ratio at rest; never starts a goal."""
import datetime,hashlib,importlib.util,json,os,subprocess,sys,urllib.request,zipfile
from pathlib import Path
HERE=Path(__file__).resolve().parent
ROOT=Path('/home/mirs2601/mirs260x_migration')
TARGET=ROOT/'tools/distance_settings.py'
sha=lambda data:hashlib.sha256(data).hexdigest()


def state():
    with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=3) as r:s=json.load(r)
    if s.get('active') is not False:raise RuntimeError('Stop navigation before changing distance ratio')
    return s


def main():
    manifest=json.loads((HERE/'distance-manifest.json').read_text())
    new=(HERE/'candidate/tools/distance_settings.py').read_bytes();old=TARGET.read_bytes()
    assert sha(new)==manifest['after'] and sha(old)==manifest['before'],'Distance settings changed; inspect before applying'
    subprocess.run([sys.executable,str(HERE/'test_distance_update.py')],check=True,timeout=20)
    sys.path.insert(0,str(ROOT/'tools'))
    from mirs_command import start,processes
    from reload_motion import wait_zero_output,reload_motion
    spec=importlib.util.spec_from_file_location('verified_stationary_checks',ROOT/'updates/robot-settings-1rad-20261031/apply_update.py')
    checks=importlib.util.module_from_spec(spec);spec.loader.exec_module(checks)
    import fcntl
    report={'applied':False,'motion_requested':False,'release_requested':False}
    with (ROOT/'logs/mirs-command.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        before=state();wait_zero_output();report['guard_before']=checks.scan_state()
        protected={name:sha((ROOT/'tools'/name).read_bytes()) for name in manifest['protected_files']}
        backup=ROOT/'backups'/('before-distance-calibration-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'.zip')
        with zipfile.ZipFile(backup,'x',zipfile.ZIP_DEFLATED) as z:
            z.writestr('tools/distance_settings.py',old);z.writestr('navigation.json',json.dumps(before))
            z.write(HERE/manifest.get('measurement_file','first-trial-analysis.json'),'measurement.json')
        report['backup']=str(backup)
        temp=TARGET.with_name('.distance_settings.py.measured-'+str(os.getpid()))
        try:
            with temp.open('xb') as f:f.write(new);f.flush();os.fsync(f.fileno())
            os.chmod(temp,TARGET.stat().st_mode&0o777);temp.replace(TARGET)
            sys.modules.pop('distance_settings',None)
            reload_motion(ROOT,start,processes)
            after=state();wait_zero_output();report['guard_after']=checks.scan_state()
            assert after['provisional_distance_correction']['settings_id']==manifest['distance_settings_id']
            for key in ('obstacle_stop_enabled','encoder_enabled','motion_settings_id','turn_settings_id','max_angular_speed_rad_s'):
                assert before[key]==after[key],key+' unexpectedly changed'
            for name,digest in protected.items():assert sha((ROOT/'tools'/name).read_bytes())==digest,name+' changed'
            report.update(applied=True,new_ratio=after['provisional_distance_correction']['map_metres_per_real_metre'],navigation_after=after)
        except Exception as error:
            report['error']=str(error)
            report['failure_note']='No automatic guard restart or stop release on verification failure; inspect current state and backup.'
            raise
        finally:
            if temp.exists():temp.unlink()
            (HERE/'distance-apply-result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
            print(json.dumps(report,ensure_ascii=False),flush=True)


if __name__=='__main__':main()
