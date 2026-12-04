"""Test equal PWM, back up current sources/images, then build without upload."""
from pathlib import Path
import datetime,fcntl,hashlib,json,os,subprocess,sys,zipfile
ROOT=Path('/home/mirs2601/mirs260x_migration');HERE=Path(__file__).resolve().parent
sha=lambda b:hashlib.sha256(b).hexdigest()
FW_FILES={'include/open_loop_control.hpp'}
baseline=json.loads((HERE/'firmware-baseline.json').read_text())
for name,h in baseline.items():assert sha((ROOT/name).read_bytes())==h,name
test=subprocess.run([sys.executable,str(HERE/'test_firmware.py')],capture_output=True,text=True,timeout=30)
(HERE/'firmware-host-test.log').write_text(test.stdout+test.stderr)
if test.returncode:raise RuntimeError('Candidate MCU host tests failed: '+test.stderr)
print('ACTUAL_FIRMWARE_HOST_TESTS_PASSED',flush=True)
sys.path.insert(0,str(ROOT/'tools'))
from reload_motion import wait_zero_output
fw=ROOT/'firmware/mirs_esp_pio';images=fw/'.pio/build/esp32dev'
report={'uploaded':False,'motor_motion_requested':False}
with (ROOT/'logs/mirs-command.lock').open('a') as lock:
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB);wait_zero_output()
    backup=ROOT/'backups'/('before-pwm-equal-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'.zip')
    originals={name:(fw/name).read_bytes() for name in FW_FILES}
    with zipfile.ZipFile(backup,'x',zipfile.ZIP_DEFLATED) as z:
        for name in FW_FILES:z.write(fw/name,'firmware/mirs_esp_pio/'+name)
        for file in images.glob('*.bin'):z.write(file,'flash-images/'+file.name)
        z.writestr('firmware-baseline.json',json.dumps(baseline,indent=2))
    report['backup']=str(backup);print('BACKUP_SAVED',backup,flush=True)
    try:
        for name in FW_FILES:(fw/name).write_bytes((HERE/'candidate/firmware'/name).read_bytes())
        env=dict(os.environ,PLATFORMIO_CORE_DIR=str(ROOT/'tools/pio-core'))
        with (HERE/'build.log').open('w') as log:
            subprocess.run([str(ROOT/'tools/pio-env/bin/pio'),'run','-e','esp32dev','--jobs','1'],cwd=fw,env=env,stdout=log,stderr=subprocess.STDOUT,check=True)
        report.update(build_success=True,source_sha256={n:sha((fw/n).read_bytes()) for n in FW_FILES},
                      firmware_sha256=sha((images/'firmware.bin').read_bytes()),pwm_limit=100,turn_min_pwm_left=60,turn_min_pwm_right=60,
                      open_loop_gain_left=300.,open_loop_gain_right=300.)
    except Exception as error:
        for name,data in originals.items():(fw/name).write_bytes(data)
        with zipfile.ZipFile(backup) as z:
            for name in z.namelist():
                if name.startswith('flash-images/'):(images/Path(name).name).write_bytes(z.read(name))
        report.update(build_success=False,error=str(error),source_and_images_restored=True)
        raise
    finally:(HERE/'build-result.json').write_text(json.dumps(report,indent=2))
print('CANDIDATE_BUILT_NOT_UPLOADED',json.dumps(report),flush=True)
