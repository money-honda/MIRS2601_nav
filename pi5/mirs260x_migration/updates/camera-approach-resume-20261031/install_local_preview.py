"""Install the tested local-sensor controller in hard preview-only mode at rest."""
import datetime,hashlib,json,os,signal,subprocess,sys,time,urllib.request,zipfile
from pathlib import Path
ROOT=Path('/home/mirs2601/mirs260x_migration')
P=ROOT/'updates/camera-approach-resume-20261031'
NAMES=('camera_lidar_navigation.py','local_approach_settings.py')
def sha(data):return hashlib.sha256(data).hexdigest()
def main():
    test=json.loads((P/'local-test-package/ros-local-results.json').read_text())
    assert test['success'] and test['final_zero'] and test['domain']==119
    sys.path.insert(0,str(ROOT/'tools'))
    from reload_motion import wait_zero_output
    wait_zero_output()
    with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=3) as r:nav=json.load(r)
    assert nav.get('active') is False
    launch=json.loads((P/'launch.json').read_text());pid=launch['approach_pid'];proc=Path('/proc')/str(pid)
    argv=[x.decode() for x in (proc/'cmdline').read_bytes().split(b'\0') if x]
    assert proc.stat().st_uid==os.getuid()
    assert argv[1] in ('tools/camera_approach/visual_navigation.py',str(ROOT/'tools/camera_approach/visual_navigation.py'))
    candidate=P/'local-test-package/candidate/tools/camera_approach';target=ROOT/'tools/camera_approach'
    data={name:(candidate/name).read_bytes() for name in NAMES}
    for name in NAMES:
        assert not (target/name).exists(),name
        compile(data[name],name,'exec')
    stamp=datetime.datetime.now().strftime('%Y%m%d-%H%M%S');backup=ROOT/'backups'/('before-local-camera-preview-'+stamp+'.zip')
    with zipfile.ZipFile(backup,'x') as z:
        z.writestr('launch.json',json.dumps(launch));z.writestr('old-arguments.json',json.dumps(argv))
        z.writestr('new-files.json',json.dumps({n:sha(d) for n,d in data.items()}))
    os.kill(pid,signal.SIGINT);deadline=time.monotonic()+10
    while proc.exists() and time.monotonic()<deadline:time.sleep(.1)
    if proc.exists():raise RuntimeError('Previous approach controller has not stopped')
    changed=[];child=None;report={'backup':str(backup),'motion_started':False,'motion_capable':False}
    try:
        for name,contents in data.items():
            temporary=target/('.'+name+'.install-'+str(os.getpid()))
            with temporary.open('xb') as f:f.write(contents);f.flush();os.fsync(f.fileno())
            os.chmod(temporary,0o644);temporary.replace(target/name);changed.append(name)
        log=ROOT/'logs'/('camera-lidar-preview-'+stamp+'.log')
        # --enable-motion is deliberately absent. Even the start service refuses
        # to create a motion publisher in this mode.
        with log.open('xb') as f:
            child=subprocess.Popen(['python3',str(target/'camera_lidar_navigation.py')],cwd=ROOT,
                                   stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
        time.sleep(2)
        if child.poll() is not None:raise RuntimeError('Preview controller exited; see '+str(log))
        wait_zero_output()
        launch.update(approach_pid=child.pid,approach_log=str(log),approach_mode='camera_lidar_local',motion_capable=False)
        (P/'launch.json').write_text(json.dumps(launch,indent=2))
        report.update(success=True,pid=child.pid,log=str(log),files={n:sha(d) for n,d in data.items()},zero_output_verified=True)
    except Exception as e:
        report['error']=str(e)
        if child is not None and child.poll() is None:child.send_signal(signal.SIGINT);child.wait(timeout=10)
        for name in changed:
            f=target/name;assert f.parent==target and sha(f.read_bytes())==sha(data[name]);f.unlink()
        log=ROOT/'logs'/('camera-approach-restored-'+stamp+'.log')
        with log.open('xb') as f:
            restored=subprocess.Popen(['python3',str(target/'visual_navigation.py')],cwd=ROOT,
                                      stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
        launch.update(approach_pid=restored.pid,approach_log=str(log));(P/'launch.json').write_text(json.dumps(launch,indent=2))
        report['rollback']='Original idle approach controller restored';raise
    finally:
        (P/'local-preview-install.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2),flush=True)
if __name__=='__main__':main()
