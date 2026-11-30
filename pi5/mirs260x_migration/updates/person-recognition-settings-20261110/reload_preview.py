"""Apply recognition settings while stopped; always launch preview-only."""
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
TRIAL=ROOT/'updates/person-approach-trial-20261110'

def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()

def atomic(path,data):
    temp=path.with_name('.'+path.name+'.recognition-'+str(os.getpid()))
    try:
        with temp.open('xb') as f:f.write(data);f.flush();os.fsync(f.fileno())
        temp.chmod(path.stat().st_mode&0o777 if path.exists() else 0o644)
        os.replace(temp,path)
    finally:
        if temp.exists():temp.unlink()

def camera_status():return json.load(urllib.request.urlopen('http://127.0.0.1:8770/status',timeout=3))

def approach_status():
    result=subprocess.run([sys.executable,str(ROOT/'tools/camera_approach/control.py'),'status'],
                          cwd=ROOT,capture_output=True,text=True,timeout=12,check=True)
    return json.loads(result.stdout)

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--install',action='store_true');args=p.parse_args()
    assert os.environ.get('ROS_DOMAIN_ID')=='90'
    sys.path.insert(0,str(ROOT/'tools'))
    from reload_motion import wait_zero_output
    from live_view_recovery import owns,stop_owned,get_json
    manifest=json.loads((HERE/'manifest.json').read_text())
    protected_names=['tools/pin_navigation.py','tools/pin_nav_core.py','tools/virtual_walls.py',
        'tools/motion_settings.py','tools/person_approach/person_target.py',
        'tools/camera_approach/camera_lidar_navigation.py','tools/camera_approach/protocol.py',
        'tools/camera_identity_approach/state.py','tools/camera_identity_approach/pipeline.py',
        'firmware/mirs_esp_pio/.pio/build/esp32dev/firmware.bin']
    protected={n:sha(ROOT/n) for n in protected_names}
    with (ROOT/'logs/mirs-command.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        assert get_json('http://127.0.0.1:8767/status')['active'] is False
        before=approach_status();assert before['motion_capable'] is False and before['motion_enabled'] is False
        wait_zero_output()
        state=json.loads((TRIAL/'launch.json').read_text())
        for kind in ('camera','approach'):
            v=state[kind];assert owns(v['pid'],Path(v['args'][1]),True),kind
        originals={}
        if args.install:
            for name,h in manifest['before'].items():assert sha(ROOT/name)==h,name
            for name,h in manifest['candidate'].items():
                assert sha(HERE/'candidate'/name)==h,name
                if name not in manifest['before']:assert not (ROOT/name).exists(),name
                originals[name]=(ROOT/name).read_bytes() if (ROOT/name).exists() else None
            backup=ROOT/'backups'/('before-recognition-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S')+'.zip')
            with zipfile.ZipFile(backup,'x',zipfile.ZIP_DEFLATED) as z:
                for name,data in originals.items():
                    if data is not None:z.writestr(name,data)
                z.writestr('launch.json',json.dumps(state))
        else:backup=None
        stopped=[];installed=False
        try:
            for kind in ('camera','approach'):
                v=state[kind];stop_owned(v['pid'],Path(v['args'][1]),True);stopped.append(kind)
            if args.install:
                installed=True
                for name in manifest['candidate']:atomic(ROOT/name,(HERE/'candidate'/name).read_bytes())
            # Invalid settings fail before any new camera/controller is launched.
            subprocess.run([sys.executable,str(ROOT/'tools/camera_identity_approach/recognition_settings.py'),'show'],
                           check=True,capture_output=True,text=True,timeout=5)
            env=os.environ.copy();env.update(MIRS_SFACE_BACKEND='onnxruntime',MIRS_SELECTED_FACE_TRACKING='1',
                MIRS_SFACE_PROVENANCE=str(ROOT/'updates/camera-approach-resume-20261031/sface-runtime-provenance.json'))
            commands={'camera':[str(ROOT/'.venvs/camera-pose-20261019/bin/python'),
                str(ROOT/'tools/camera_identity_approach/preview.py'),'--width','1280','--height','720'],
                'approach':[sys.executable,str(TRIAL/'launch_approach.py')]}
            for kind,command in commands.items():
                log=HERE/(kind+'-'+datetime.datetime.now().strftime('%H%M%S-%f')+'.log')
                with log.open('xb') as f:child=subprocess.Popen(command,cwd=ROOT,env=env,stdin=subprocess.DEVNULL,
                            stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
                state[kind]={'pid':child.pid,'args':command,'log':str(log)}
                (TRIAL/'launch.json').write_text(json.dumps(state,indent=2))
            deadline=time.monotonic()+25
            while time.monotonic()<deadline:
                try:
                    camera=camera_status()
                    if camera.get('state')=='live' and camera.get('fresh'):break
                except (OSError,ValueError):pass
                time.sleep(.25)
            else:raise RuntimeError('Camera preview did not become live')
            after=approach_status();assert after['motion_capable'] is False and after['motion_enabled'] is False
            wait_zero_output()
            for name,h in protected.items():assert sha(ROOT/name)==h,name
            trial_hashes=json.loads((TRIAL/'trial-source-hashes.json').read_text())
            for name in list(trial_hashes)+list(manifest['candidate']):trial_hashes[name]=sha(ROOT/name)
            (TRIAL/'trial-source-hashes.json').write_text(json.dumps(trial_hashes,indent=2))
            report={'applied':True,'installed':args.install,'motion_started':False,'zero_output_verified':True,
                    'preview_only':True,'protected_files_unchanged':True,'backup':str(backup) if backup else None,
                    'settings':json.loads((ROOT/'tools/camera_identity_approach/recognition_settings.json').read_text()),
                    'camera_state':camera['state'],'approach':after}
            (HERE/'deployment.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
            print(json.dumps(report,ensure_ascii=False),flush=True)
        except BaseException:
            # Leave any new controller stopped. Restore only our own exact candidate bytes.
            for kind in ('camera','approach'):
                v=state[kind]
                if owns(v['pid'],Path(v['args'][1]),True):stop_owned(v['pid'],Path(v['args'][1]),True)
            if installed:
                for name,data in originals.items():
                    if not (ROOT/name).exists():continue
                    if sha(ROOT/name)!=manifest['candidate'][name]:continue
                    if data is None:(ROOT/name).unlink()
                    else:atomic(ROOT/name,data)
            raise

if __name__=='__main__':main()
