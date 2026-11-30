"""Apply reviewed source only while idle; reload guard/nav without starting motion."""
from pathlib import Path
import sys,json,hashlib,fcntl,shutil,time,os,subprocess,importlib
ROOT=Path('/home/mirs2601/mirs260x_migration');HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'tools'))
import reload_motion
from live_view_recovery import require_idle

def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest() if path.exists() else None

def main():
    manifest=json.loads((HERE/'manifest.json').read_text())
    locks=[]
    for name in ['mirs-command.lock','body-approach-test.lock']:
        f=(ROOT/'logs'/name).open('a');fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB);locks.append(f)
    running=[]
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit():continue
        try:args=(proc/'cmdline').read_bytes().split(b'\0')
        except (OSError,PermissionError):continue
        if len(args)>1 and any(x in os.fsdecode(args[1]) for x in ['gaze-approach-test-20261113/','body-approach-test-20261112/','one-look-approach-20261110/run_once.py']):running.append(proc.name)
    if running:raise RuntimeError('人物接近テストが実行中です。先に停止してください: '+str(running))
    for row in manifest:
        if digest(ROOT/row['path'])!=row['before_sha256']:raise RuntimeError('実機ファイルが更新されています: '+row['path'])
        if digest(HERE/'candidate'/row['path'])!=row['after_sha256']:raise RuntimeError('候補が一致しません: '+row['path'])
    reload_motion.wait_zero_output();require_idle(ROOT)
    backup=ROOT/'backups'/('geometry-settings-'+time.strftime('%Y%m%d-%H%M%S'));backup.mkdir()
    for row in manifest:
        p=ROOT/row['path']
        if digest(p)!=row['before_sha256']:raise RuntimeError('反映前に他の変更を検出: '+row['path'])
        if p.exists():
            dest=backup/row['path'];dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,dest)
    (backup/'manifest.json').write_text(json.dumps(manifest,indent=2))
    for row in manifest:
        target=ROOT/row['path'];temp=target.with_name(target.name+'.geometry-pending')
        shutil.copy2(HERE/'candidate'/row['path'],temp);os.replace(temp,target)
    # Import only after deployment, then use direct start to avoid nested CLI locks.
    importlib.invalidate_caches();importlib.reload(reload_motion)
    import mirs_command
    reload_motion.reload_motion(ROOT,mirs_command.start,mirs_command.processes)
    reload_motion.wait_zero_output()
    from live_view_recovery import get_json
    state=get_json('http://127.0.0.1:8767/status')
    assert state['active'] is False and state.get('geometry_settings_match') is True
    from robot_shape_settings import SETTINGS
    record={'backup':str(backup),'settings':SETTINGS.status(),'nav_geometry_id':state.get('geometry_settings_id'),
            'nav_geometry_match':state.get('geometry_settings_match'),'robot_radius_m':state.get('robot_radius_m'),
            'final_zero_verified':True,'motion_started':False,'manifest':manifest}
    (HERE/'deployment.json').write_text(json.dumps(record,ensure_ascii=False,indent=2))
    print('GEOMETRY_DEPLOYMENT',json.dumps(record,ensure_ascii=False),flush=True)

if __name__=='__main__':main()
