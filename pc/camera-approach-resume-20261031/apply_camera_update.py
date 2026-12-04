"""Restart only the idle camera after tests, source checks and zero-output checks."""
import datetime,hashlib,json,os,signal,subprocess,sys,time,urllib.request,zipfile
from pathlib import Path
ROOT=Path('/home/mirs2601/mirs260x_migration')
PACKAGE=ROOT/'updates/camera-approach-resume-20261031'
CAMERA=ROOT/'tools/camera_identity_approach'
def sha(data):return hashlib.sha256(data).hexdigest() if data is not None else None
def atomic(path,data):
    tmp=path.with_name('.'+path.name+'.camera-'+str(os.getpid()))
    try:
        with tmp.open('xb') as f:f.write(data);f.flush();os.fsync(f.fileno())
        os.chmod(tmp,path.stat().st_mode & 0o777 if path.exists() else 0o644);tmp.replace(path)
    finally:
        if tmp.exists():tmp.unlink()
def start_camera(environment,log):
    with log.open('xb') as stream:
        return subprocess.Popen([str(ROOT/'.venvs/camera-pose-20261019/bin/python'),str(CAMERA/'preview.py'),
                                 '--width','1280','--height','720'],cwd=ROOT,env=environment,
                                stdin=subprocess.DEVNULL,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
def main():
    manifest=json.loads((PACKAGE/'test-package/camera-fix-manifest.json').read_text())
    assert set(manifest)=={'detector.py','face_identity.py','face_tracking.py'}
    assert json.loads((PACKAGE/'model-parity.json').read_text())['passed']
    for name in ('camera-test.log','selected-test.log'):
        log=(PACKAGE/name).read_text();assert '\nOK\n' in log and 'FAILED' not in log,name
    original={name:(CAMERA/name).read_bytes() if (CAMERA/name).exists() else None for name in manifest}
    for name in manifest:
        assert sha(original[name])==manifest[name]['before'],name
        data=(PACKAGE/'test-package/candidate/tools/camera_identity_approach'/name).read_bytes()
        assert sha(data)==manifest[name]['after'];compile(data,name,'exec')
    sys.path.insert(0,str(ROOT/'tools'))
    from reload_motion import wait_zero_output
    wait_zero_output()
    state=json.loads((PACKAGE/'launch.json').read_text());oldpid=state['camera_pid']
    proc=Path('/proc')/str(oldpid)
    argv=[x.decode() for x in (proc/'cmdline').read_bytes().split(b'\0') if x]
    # PR_SET_DUMPABLE=0 intentionally denies /proc/PID/cwd. Keep that privacy
    # protection and verify the recorded PID, owner and exact launch arguments.
    assert proc.stat().st_uid==os.getuid()
    assert argv[1] in (str(CAMERA/'preview.py'),'tools/camera_identity_approach/preview.py')
    assert argv[2:]==['--width','1280','--height','720']
    stamp=datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
    backup=ROOT/'backups'/('before-camera-tracking-'+stamp+'.zip')
    with zipfile.ZipFile(backup,'x',compression=zipfile.ZIP_DEFLATED) as z:
        for name,data in original.items():
            if data is not None:z.writestr('tools/camera_identity_approach/'+name,data)
        z.writestr('launch.json',json.dumps(state));z.writestr('manifest.json',json.dumps(manifest))
    os.kill(oldpid,signal.SIGINT)
    deadline=time.monotonic()+18
    while proc.exists() and time.monotonic()<deadline:time.sleep(.1)
    if proc.exists():raise RuntimeError('Camera has not stopped; files have not been changed')
    changed=[];new=None;report={'backup':str(backup),'motion_started':False}
    try:
        for name in manifest:
            atomic(CAMERA/name,(PACKAGE/'test-package/candidate/tools/camera_identity_approach'/name).read_bytes());changed.append(name)
        env=dict(os.environ,MIRS_SFACE_BACKEND='onnxruntime',
                 MIRS_SFACE_PROVENANCE=str(PACKAGE/'sface-runtime-provenance.json'),
                 MIRS_SELECTED_FACE_TRACKING='1',MIRS_MODEL_DIR=str(CAMERA/'assets'))
        log=ROOT/'logs'/('camera-person-fast-'+stamp+'.log');new=start_camera(env,log)
        deadline=time.monotonic()+15
        while time.monotonic()<deadline:
            if new.poll() is not None:raise RuntimeError('Camera process exited; see '+str(log))
            try:
                with urllib.request.urlopen('http://127.0.0.1:8770/status',timeout=1) as r:status=json.load(r)
                if status.get('fresh'):break
            except OSError:pass
            time.sleep(.2)
        else:raise RuntimeError('Camera did not produce fresh frames')
        wait_zero_output()
        state.update(camera_pid=new.pid,log=str(log),camera_fast_tracking=True,camera_backup=str(backup))
        (PACKAGE/'launch.json').write_text(json.dumps(state,indent=2))
        report.update(success=True,camera_pid=new.pid,log=str(log),fresh_frames=True,zero_output_verified=True)
    except Exception as e:
        report['error']=str(e)
        if new is not None and new.poll() is None:
            new.send_signal(signal.SIGINT);new.wait(timeout=18)
        for name in changed:
            assert sha((CAMERA/name).read_bytes())==manifest[name]['after'],'Concurrent source change'
            if original[name] is None:
                assert name=='face_tracking.py' and (CAMERA/name).parent==CAMERA
                (CAMERA/name).unlink()
            else:atomic(CAMERA/name,original[name])
        restored=start_camera(dict(os.environ),ROOT/'logs'/('camera-person-restored-'+stamp+'.log'))
        state['camera_pid']=restored.pid;(PACKAGE/'launch.json').write_text(json.dumps(state,indent=2))
        report['rollback']='Original camera restored';raise
    finally:
        (PACKAGE/'camera-apply-result.json').write_text(json.dumps(report,indent=2))
        print(json.dumps(report,indent=2),flush=True)
if __name__=='__main__':main()
