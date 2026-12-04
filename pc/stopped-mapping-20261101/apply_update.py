"""Bench-Pi update; requires robot devices disconnected and all services stopped."""
import datetime,fcntl,hashlib,importlib.util,json,os,py_compile,subprocess,sys,zipfile
from pathlib import Path
HERE=Path(__file__).resolve().parent;ROOT=Path('/home/mirs2601/mirs260x_migration')
BASELINE={
 'tools/lidar_reference_frame.py':'4249a4db1f9d4c3ffc71a188b6b11cd5485ce9672faef757fd9326ed819eb4f3',
 'tools/pin_navigation.py':'cee9a978f963d84ed05b4715e6f68abbb185b6d41e3ebdc4a463d9ebd0fb1a1b',
 'tools/dynamic_map.py':'bb96441ec467a974a4cf56c39aa1e7df1f949e918cddca16ecc57165002686e5',
 'tools/mobile-mapping/mapping-y-forward.launch.py':'99451c0d49cc49c15fe04ff53acd2d34aab81888d06c888d316a1979a583b18c',
 'tools/mobile-mapping/params-lidar-pose-20261013.yaml':'e4cccbad696fe92022d5a6fe811a2021bb2af6f390e5bc7f7b1cce1100e32edc',
 'tools/stopped_mapping_core.py':None,'tools/stopped_mapping_settings.py':None}
def sha(data):return hashlib.sha256(data).hexdigest()
def atomic(path,data):
    temp=path.with_name('.'+path.name+'.stopped-mapping-'+str(os.getpid()))
    try:
        with temp.open('xb') as out:out.write(data);out.flush();os.fsync(out.fileno())
        os.chmod(temp,path.stat().st_mode&0o777 if path.exists() else 0o644);temp.replace(path)
    finally:
        if temp.exists():temp.unlink()
def main():
    assert os.name=='posix' and os.environ.get('ROS_DOMAIN_ID')=='90'
    sys.path.insert(0,str(ROOT/'tools'))
    from mirs_command import processes,EXECUTABLES,PORTS,SERIAL
    def disconnected():
        state={name:processes(exe) for name,exe in EXECUTABLES.items()}
        for name in ('lidar_reference_frame.py','odometry_publisher','static_transform_publisher','dynamic_map.py',
                     'camera_lidar_navigation.py','visual_navigation.py','person_navigation.py'):
            state[name]=processes(name)
        assert not any(state.values()),'Robot services must be stopped; no automatic stop or restart is performed'
        assert not any((SERIAL/name).exists() for name in PORTS.values()),'Robot serial devices are connected'
        return state
    for name in ('test_stopped_mapping.py','test_navigation_pause.py'):
        subprocess.run([sys.executable,str(HERE/name)],check=True,timeout=30)
    for name in ('ros-verification','ros-navigation-verification'):
        assert json.loads((HERE/name/'result.json').read_text()).get('passed') is True,'Missing successful isolated test: '+name
    manifest=json.loads((HERE/'manifest.json').read_text());candidates={name:(HERE/'candidate'/name).read_bytes() for name in BASELINE}
    for name,data in candidates.items():assert sha(data)==manifest['files'][name],name
    protected_names=['tools/'+name for name in ('motion_settings.py','turn_settings.py','timed_rotation.py','distance_settings.py',
                     'encoder_runtime.json','encoder_runtime.py','self_filter_config.json','self_filter_model.py')]
    protected_names+=['firmware/mirs_esp_pio/include/open_loop_control.hpp','firmware/mirs_esp_pio/src/main.cpp']
    with (ROOT/'logs/mirs-command.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB);before=disconnected()
        originals={}
        for name,expected in BASELINE.items():
            p=ROOT/name
            if expected is None:assert not p.exists(),'New module already exists: '+name;originals[name]=None
            else:
                data=p.read_bytes();assert sha(data)==expected,'Live source changed: '+name;originals[name]=data
        protected={name:sha((ROOT/name).read_bytes()) for name in protected_names}
        assert protected['firmware/mirs_esp_pio/include/open_loop_control.hpp']=='37b30cebc7d34305afe1aec21f039ac253de379854cbc2508f49e9a925ddf46e'
        backup=ROOT/'backups'/('before-stopped-mapping-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'.zip')
        with zipfile.ZipFile(backup,'x',zipfile.ZIP_DEFLATED) as z:
            for name,data in originals.items():
                if data is not None:z.writestr(name,data)
            z.writestr('new-files.json',json.dumps([name for name,data in originals.items() if data is None]))
        changed=[]
        try:
            disconnected()
            for name,data in candidates.items():atomic(ROOT/name,data);changed.append(name)
            for name in changed:
                if name.endswith('.py'):py_compile.compile(str(ROOT/name),doraise=True)
            code="import yaml; from stopped_mapping_settings import SETTINGS_ID; from stopped_mapping_core import StoppedMapping; from lidar_reference_frame import ReferenceFrame; from pin_navigation import PinNavigation; assert yaml.safe_load(open('mobile-mapping/params-lidar-pose-20261013.yaml'))['slam_toolbox']['ros__parameters']['scan_topic']=='/scan_mapping'; print(SETTINGS_ID)"
            subprocess.run([sys.executable,'-c',code],cwd=ROOT/'tools',check=True,timeout=20)
            for name,digest in protected.items():assert sha((ROOT/name).read_bytes())==digest,name
            after=disconnected()
            report={'applied':True,'offline':True,'changed_files':changed,'backup':str(backup),
                    'motion_started':False,'robot_services_started':False,'real_robot_motion_tested':False,
                    'isolated_slam_test':True,'isolated_navigation_test':True,'processes_after':after,
                    'preserved_file_sha256':protected,'installed_file_sha256':{name:sha((ROOT/name).read_bytes()) for name in changed}}
            (HERE/'deployment.json').write_text(json.dumps(report,indent=2,ensure_ascii=False))
            print('STOPPED_MAPPING_APPLIED_OFFLINE',json.dumps(report,ensure_ascii=False),flush=True)
        except BaseException:
            for name in reversed(changed):
                if originals[name] is None:(ROOT/name).unlink()
                else:atomic(ROOT/name,originals[name])
            raise
if __name__=='__main__':main()
