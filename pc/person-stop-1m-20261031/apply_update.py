"""Install the two distance-setting files. Do not start/restart any controller."""
import datetime
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import urllib.request
import zipfile

HERE=Path(__file__).resolve().parent
ROBOT=Path('/home/mirs2601/mirs260x_migration')
TARGET=ROBOT/'tools/camera_approach'
NAMES=('local_approach_settings.py','visual_range.py')
CONTROLLERS=('camera_lidar_navigation.py','visual_navigation.py','camera_navigation.py',
             'visual_target_navigation.py','person_navigation.py','run_person_approach.py','person_approach_demo.py')


def sha(data):return hashlib.sha256(data).hexdigest()


def atomic(path,data):
    temporary=path.with_name('.'+path.name+'.person-stop1m-'+str(os.getpid()))
    try:
        with temporary.open('xb') as output:output.write(data);output.flush();os.fsync(output.fileno())
        os.chmod(temporary,path.stat().st_mode&0o777);temporary.replace(path)
    finally:
        if temporary.exists():temporary.unlink()


def main():
    if os.name!='posix' or not TARGET.is_dir() or os.environ.get('ROS_DOMAIN_ID')!='90':
        raise RuntimeError('Run on the Pi in its ROS environment, domain 90')
    manifest=json.loads((HERE/'manifest.json').read_text())
    candidate={name:(HERE/'candidate/tools/camera_approach'/name).read_bytes() for name in NAMES}
    for name,data in candidate.items():
        if sha(data)!=manifest['files'][name]['after']:raise RuntimeError('Candidate changed: '+name)
        compile(data,name,'exec')
    subprocess.run([sys.executable,'-m','unittest','discover','-s',str(HERE),'-p','test_*.py','-v'],check=True,timeout=30)
    sys.path.insert(0,str(ROBOT/'tools'))
    from mirs_command import processes
    from reload_motion import wait_zero_output
    import fcntl
    def idle():
        for name in CONTROLLERS:
            if processes(name):raise RuntimeError('Stop the person-approach controller before updating: '+name)
        with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=3) as response:state=json.load(response)
        if state.get('active') is not False:raise RuntimeError('Stop navigation before updating')
        wait_zero_output()
        return state
    report={'applied':False,'motion_requested':False,'controller_started':False,'guard_restarted':False,'release_requested':False}
    with (ROBOT/'logs/mirs-command.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        originals={name:(TARGET/name).read_bytes() for name in NAMES}
        for name,data in originals.items():
            if sha(data)!=manifest['files'][name]['before']:raise RuntimeError('Live file differs from reviewed baseline: '+name)
        if sha((TARGET/'camera_lidar_navigation.py').read_bytes())!=manifest['controller_sha256']:
            raise RuntimeError('The current person controller changed; inspect before updating')
        report['navigation_before']=idle()
        (ROBOT/'backups').mkdir(exist_ok=True)
        backup=ROBOT/'backups'/('before-person-stop-1m-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'.zip')
        with zipfile.ZipFile(backup,'x',zipfile.ZIP_DEFLATED) as archive:
            for name,data in originals.items():archive.writestr('tools/camera_approach/'+name,data)
            archive.writestr('state.json',json.dumps(report))
        report['backup']=str(backup);changed=[]
        try:
            idle()
            for name,data in candidate.items():atomic(TARGET/name,data);changed.append(name)
            # Import the installed files in a fresh process. Never launch the
            # ROS controller or create a motion publisher for validation.
            check="from local_approach_settings import ApproachSettings; from visual_range import VisualTarget; s=ApproachSettings(); assert s.stop_distance_m==1.0; assert VisualTarget(None,s.reference_distance_m,s.stop_distance_m).stop_distance==1.0; print('Installed stop distance: 1.0 m')"
            subprocess.run([sys.executable,'-c',check],cwd=TARGET,check=True,timeout=10)
            report['navigation_after']=idle()
            if sha((TARGET/'camera_lidar_navigation.py').read_bytes())!=manifest['controller_sha256']:
                raise RuntimeError('Concurrent change to controller')
            report.update(applied=True,stop_distance_m=1.0,files={name:sha((TARGET/name).read_bytes()) for name in NAMES})
        except Exception as error:
            report['error']=str(error)
            for name in changed:
                if sha((TARGET/name).read_bytes())!=sha(candidate[name]):raise RuntimeError('Concurrent change prevents rollback: '+name) from error
                atomic(TARGET/name,originals[name])
            report['rollback']='Original files restored; no controller was started or restarted'
            raise
        finally:
            (HERE/'apply-result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
            print(json.dumps(report,ensure_ascii=False),flush=True)


if __name__=='__main__':main()
