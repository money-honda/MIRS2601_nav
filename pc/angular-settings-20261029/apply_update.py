"""Apply the reviewed angular setting after tests and verified idle output."""
import hashlib,json,os,py_compile,runpy,shutil,subprocess,sys,time,urllib.request,zipfile
from pathlib import Path

ROOT=Path('/home/mirs2601/mirs260x_migration')
HERE=ROOT/'updates/angular-settings-20261029'
PACKAGE=HERE/'package'
NAMES={'tools/motion_settings.py','tools/navigation_policy.py','tools/pin_nav_core.py',
       'tools/front_obstacle_stop.py','tools/pin_navigation.py'}
manifest=json.loads((PACKAGE/'manifest.json').read_text())
assert set(manifest['files'])==NAMES

def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def status():
    with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=5) as r:return json.load(r)
def assert_unchanged():
    for name in NAMES:
        if digest(ROOT/name)!=manifest['expected_before'][name]:
            raise RuntimeError('File changed since backup: '+name)
def assert_idle():
    if status().get('active') is not False:raise RuntimeError('Stop navigation before reloading')
def write_source(path,content):
    mode=path.stat().st_mode&0o777
    temporary=path.with_name(path.name+'.angular-update.tmp')
    temporary.write_bytes(content);temporary.chmod(mode);os.replace(temporary,path)

assert_unchanged()
# Test the new code alongside the exact dependency sources captured on the Pi.
with zipfile.ZipFile(HERE/'before.zip') as z:
    for name in z.namelist():
        if name.startswith('tools/') and '..' not in Path(name).parts:
            target=HERE/'candidate'/name;target.parent.mkdir(parents=True,exist_ok=True)
            target.write_bytes(z.read(name))
for name in NAMES:
    source=PACKAGE/'candidate'/name
    assert digest(source)==manifest['files'][name]
    shutil.copyfile(source,HERE/'candidate'/name)
    py_compile.compile(str(HERE/'candidate'/name),doraise=True)
shutil.copyfile(PACKAGE/'test_motion_settings.py',HERE/'test_motion_settings.py')
tests=subprocess.run([sys.executable,str(HERE/'test_motion_settings.py')],text=True,capture_output=True)
(HERE/'tests.txt').write_text(tests.stdout+tests.stderr)
print(tests.stdout+tests.stderr,flush=True)
tests.check_returncode()
expected=runpy.run_path(str(HERE/'candidate/tools/motion_settings.py'))
assert expected['MAX_ANGULAR_SPEED']==.5
assert_idle()
sys.path.insert(0,str(ROOT/'tools'))
from reload_motion import wait_zero_output
wait_zero_output()
assert_idle();assert_unchanged()
backup=ROOT/'backups/before-angular-settings-20261029.zip'
backup.parent.mkdir(exist_ok=True)
if backup.exists():raise RuntimeError('Backup already exists; inspect before replacing')
shutil.copyfile(HERE/'before.zip',backup)
original={name:(ROOT/name).read_bytes() for name in NAMES}
for name in NAMES:write_source(ROOT/name,(PACKAGE/'candidate'/name).read_bytes())
result=subprocess.run(['bash','tools/mirs-command.sh','reload-motion'],cwd=ROOT,text=True,capture_output=True,timeout=90)
(HERE/'reload.txt').write_text(result.stdout+result.stderr)
print('RELOAD',result.returncode,result.stdout,result.stderr,flush=True)
if result.returncode:
    for name in NAMES:
        if digest(ROOT/name)!=manifest['files'][name]:
            raise RuntimeError('Unexpected concurrent edit: '+name)
    for name in NAMES:write_source(ROOT/name,original[name])
    retry=subprocess.run(['bash','tools/mirs-command.sh','reload-motion'],cwd=ROOT,text=True,capture_output=True,timeout=90)
    (HERE/'rollback.txt').write_text(retry.stdout+retry.stderr)
    raise RuntimeError('Reload failed; original files restored, rollback reload code '+str(retry.returncode))
state=status()
assert state.get('active') is False
assert state.get('motion_settings_match') is True
assert state.get('motion_settings_id')==expected['MOTION_SETTINGS_ID']
assert state.get('max_angular_speed_rad_s')==.5
wait_zero_output()
verification={'status':state,'settings':expected['SETTINGS'],'hashes':{name:digest(ROOT/name) for name in NAMES},
              'unchanged_files':{},'verified_at':time.time(),'zero_output_verified':True,'driving_test':False}
for name in ('tools/encoder_runtime.json','firmware/mirs_esp_pio/src/main.cpp',
             'firmware/mirs_esp_pio/include/open_loop_control.hpp','firmware/mirs_esp_pio/include/hardware_config.hpp'):
    current=digest(ROOT/name)
    assert current==manifest['expected_before'][name]
    verification['unchanged_files'][name]=current
(HERE/'verification.json').write_text(json.dumps(verification,ensure_ascii=False,indent=2))
print('VERIFIED',json.dumps(expected['SETTINGS']),flush=True)
