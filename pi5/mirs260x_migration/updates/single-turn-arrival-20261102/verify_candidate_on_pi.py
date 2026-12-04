"""Compile in a private project copy. No upload, commands, or process restart."""
from pathlib import Path
import hashlib
import json
import os
import shutil
import subprocess
import sys
import time

ROOT=Path('/home/mirs2601/mirs260x_migration')
PACKAGE=Path(__file__).resolve().parent
manifest=json.loads((PACKAGE/'manifest.json').read_text())


def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()


def unchanged():
    for name,sha in manifest['base'].items():
        assert digest(ROOT/name)==sha,'Live source changed: '+name


result={'passed':False,'firmware_uploaded':False,'robot_motion_command_sent':False}
started=time.time()
try:
    unchanged()
    for script in ['test_changes.py','test_firmware.py']:
        with (PACKAGE/(script+'.log')).open('w') as log:
            subprocess.run([sys.executable,str(PACKAGE/script)],cwd=PACKAGE,stdout=log,stderr=subprocess.STDOUT,check=True)
        print('PASS',script,flush=True)
    source=ROOT/'firmware/mirs_esp_pio'
    build=PACKAGE/'build-project'
    assert build.resolve().parent==PACKAGE.resolve(),'Build directory escaped the update folder'
    shutil.copytree(source,build,ignore=shutil.ignore_patterns('.git','.pio','__pycache__','*.before*'),dirs_exist_ok=True)
    for name in ['include/open_loop_control.hpp','src/main.cpp']:
        shutil.copy2(PACKAGE/'candidate/firmware/mirs_esp_pio'/name,build/name)
    for name in ['include/hardware_config.hpp','platformio.ini']:
        assert digest(build/name)==digest(source/name),name
    print('Copying dependency cache into the private build directory',flush=True)
    (build/'.pio').mkdir(exist_ok=True)
    if not (build/'.pio/libdeps').exists():
        shutil.copytree(source/'.pio/libdeps',build/'.pio/libdeps',symlinks=True)
    print('Compiling ESP32 firmware (build only)',flush=True)
    with (PACKAGE/'pio-build.log').open('w') as log:
        env=dict(os.environ,PLATFORMIO_CORE_DIR=str(ROOT/'tools/pio-core'))
        process=subprocess.run([str(ROOT/'tools/pio-env/bin/pio'),'run','--project-dir',str(build),'--jobs','1'],
            cwd=build,env=env,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,timeout=900)
    assert process.returncode==0,'ESP32 compile failed; see pio-build.log'
    binary=build/'.pio/build/esp32dev/firmware.bin'
    assert binary.is_file()
    unchanged()
    result.update(passed=True,python_tests=9,firmware_host_test=True,firmware_binary=str(binary),
                  firmware_binary_sha256=digest(binary),live_sources_unchanged=True,
                  elapsed_s=time.time()-started)
    print('PASS ESP32 build',result['firmware_binary_sha256'],flush=True)
finally:
    (PACKAGE/'pi-verification.json').write_text(json.dumps(result,indent=2))
