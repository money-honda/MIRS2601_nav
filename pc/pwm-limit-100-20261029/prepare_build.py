"""Back up recoverable old images, apply cap 100, test and build; no upload."""
from pathlib import Path
import hashlib,json,os,subprocess,sys,zipfile
ROOT=Path('/home/mirs2601/mirs260x_migration');HERE=Path(__file__).resolve().parent
baseline=json.loads((HERE/'baseline.json').read_text())
for path,h in baseline.items():assert hashlib.sha256((ROOT/path).read_bytes()).hexdigest()==h,path
sys.path.insert(0,str(ROOT/'tools'))
from reload_motion import wait_zero_output
wait_zero_output()
backup=ROOT/'backups/before-pwm100-20261029.zip'
if backup.exists():raise RuntimeError('Backup exists; inspect before retrying')
binary_dir=ROOT/'firmware/mirs_esp_pio/.pio/build/esp32dev'
assert (binary_dir/'firmware.bin').is_file()
with zipfile.ZipFile(backup,'w',zipfile.ZIP_DEFLATED) as z:
    for path in baseline:z.write(ROOT/path,path)
    for path in binary_dir.glob('*.bin'):z.write(path,str(path.relative_to(ROOT)))
    z.writestr('source-baseline.json',json.dumps(baseline,indent=2))
print('Original source and flash images backed up: '+str(backup),flush=True)
path='firmware/mirs_esp_pio/include/open_loop_control.hpp'
old=(ROOT/path).read_text();new=(HERE/'candidate'/path).read_text()
assert old.replace('OPEN_LOOP_MAX_PWM = 60.0;','OPEN_LOOP_MAX_PWM = 100.0;')==new
(ROOT/path).write_bytes((HERE/'candidate'/path).read_bytes())
subprocess.run(['python3',str(HERE/'test_firmware.py')],check=True)
env=dict(os.environ,PLATFORMIO_CORE_DIR=str(ROOT/'tools/pio-core'))
with (HERE/'build.log').open('w') as log:
    subprocess.run([str(ROOT/'tools/pio-env/bin/pio'),'run','-e','esp32dev'],cwd=ROOT/'firmware/mirs_esp_pio',env=env,stdout=log,stderr=subprocess.STDOUT,check=True)
result={'build_success':True,'source_sha256':hashlib.sha256((ROOT/path).read_bytes()).hexdigest(),
        'firmware_sha256':hashlib.sha256((binary_dir/'firmware.bin').read_bytes()).hexdigest(),'pwm_limit_both':100,'uploaded':False}
(HERE/'build-result.json').write_text(json.dumps(result,indent=2))
print('Build succeeded; PWM cap 100 for both sides; not uploaded yet.',flush=True)
