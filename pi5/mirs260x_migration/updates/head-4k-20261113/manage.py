"""Switch only the preview camera process, with a saved restoration record."""
import argparse,fcntl,json,math,os,signal,subprocess,sys,time,urllib.request
from pathlib import Path
ROOT=Path('/home/mirs2601/mirs260x_migration');HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'tools'))
from reload_motion import wait_zero_output
STATE=HERE/'session.json'
ORIGINAL=ROOT/'tools/camera_identity_approach/preview.py'

def processes(script):
    result=[]
    for p in Path('/proc').iterdir():
        if not p.name.isdigit():continue
        try:
            args=[os.fsdecode(x) for x in (p/'cmdline').read_bytes().split(b'\0') if x]
            if len(args)>1 and args[1]==str(script) and p.stat().st_uid==os.getuid():result.append((int(p.name),args))
        except (FileNotFoundError,ProcessLookupError,PermissionError):pass
    return result

def stop_owned(pid,script):
    if pid not in [p for p,a in processes(script)]:return
    os.kill(pid,signal.SIGINT);end=time.monotonic()+15
    while time.monotonic()<end:
        if pid not in [p for p,a in processes(script)]:return
        time.sleep(.1)
    raise RuntimeError('カメラが終了しません。別プロセスは起動しません')

def launch(args,name):
    log=ROOT/'logs'/('head-detail-'+name+'-'+time.strftime('%Y%m%d-%H%M%S')+'.log')
    env=os.environ.copy();env.update(MIRS_SFACE_BACKEND='onnxruntime',MIRS_SELECTED_FACE_TRACKING='1',
        MIRS_SFACE_PROVENANCE=str(ROOT/'updates/camera-approach-resume-20261031/sface-runtime-provenance.json'))
    with log.open('xb') as f:child=subprocess.Popen(args,cwd=ROOT,env=env,stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
    return child.pid,str(log)

def restore(state):
    if not state.get('original_args') or processes(ORIGINAL):return
    pid,log=launch(state['original_args'],'restored')
    p=ROOT/'updates/person-approach-trial-20261110/launch.json'
    if p.exists():
        data=json.loads(p.read_text());data['camera'].update(pid=pid,args=state['original_args'],log=log);p.write_text(json.dumps(data,indent=2))
    print('通常カメラを再起動しました',flush=True)

def main():
    parser=argparse.ArgumentParser();parser.add_argument('action',choices=['start','stop'])
    parser.add_argument('--width',type=int,default=1920);parser.add_argument('--height',type=int,default=1080)
    parser.add_argument('--max-fps',type=float,default=5.);a=parser.parse_args()
    if not math.isfinite(a.max_fps) or not .5<=a.max_fps<=10:parser.error('max-fps must be between 0.5 and 10')
    if (a.width,a.height) not in [(1280,720),(1920,1080),(3840,2160)]:parser.error('Unsupported resolution')
    camera_lock=(ROOT/'logs/head-detail-test.lock').open('w')
    fcntl.flock(camera_lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    if a.action=='stop':
        if not STATE.exists():raise RuntimeError('このテストの起動記録がありません')
        state=json.loads(STATE.read_text())
        if state.get('original_args'):wait_zero_output()
        stop_owned(state['pid'],HERE/'preview.py');restore(state);STATE.unlink();return
    if STATE.exists() or processes(HERE/'preview.py'):raise RuntimeError('先に manage.py stop で既存テストを終了してください')
    for path in [ROOT/'updates/body-approach-test-20261112/run_test.py',ROOT/'updates/one-look-approach-20261110/run_once.py']:
        if processes(path):raise RuntimeError('先に人物接近テストを終了してください')
    old=processes(ORIGINAL)
    if len(old)>1:raise RuntimeError('通常カメラが重複しています')
    state={'original_args':old[0][1] if old else None}
    if old:
        wait_zero_output()
        stop_owned(old[0][0],ORIGINAL)
    try:
        pid,log=launch([str(ROOT/'.venvs/camera-pose-20261019/bin/python'),str(HERE/'preview.py'),'--width',str(a.width),'--height',str(a.height),'--max-fps',str(a.max_fps)],'test')
        state.update(pid=pid,log=log);STATE.write_text(json.dumps(state,indent=2))
        end=time.monotonic()+40
        while time.monotonic()<end:
            try:
                with urllib.request.urlopen('http://127.0.0.1:8772/status',timeout=1) as r:status=json.load(r)
                if status.get('state')=='error':raise RuntimeError(status.get('message'))
                if status.get('fresh'):
                    print('頭部拡大テスト起動',json.dumps(status,ensure_ascii=False),flush=True);return
            except OSError:pass
            time.sleep(.5)
        raise RuntimeError('頭部拡大テストの映像が届きません。'+log)
    except Exception:
        if 'pid' in state:stop_owned(state['pid'],HERE/'preview.py')
        restore(state)
        if STATE.exists():STATE.unlink()
        raise

if __name__=='__main__':main()
