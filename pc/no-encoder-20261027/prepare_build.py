"""Back up original sources and flash images; build only, never flash or drive."""
from pathlib import Path
import hashlib,json,shutil,subprocess,tarfile
ROOT=Path('/home/mirs2601/mirs260x_migration')
HERE=Path(__file__).resolve().parent
baseline=json.loads((HERE/'baseline.json').read_text())
for path,expected in baseline.items():
    actual=hashlib.sha256((ROOT/path).read_bytes()).hexdigest()
    if actual!=expected:raise RuntimeError('Baseline changed: '+path)
backup=ROOT/'backups/before-no-encoder-20261027.tar.gz'
if backup.exists():raise RuntimeError('Backup already exists; inspect before retrying')
with tarfile.open(backup,'w:gz') as archive:
    for path in baseline:archive.add(ROOT/path,arcname=path)
    for file in (ROOT/'firmware/mirs_esp_pio/.pio/build/esp32dev').glob('*'):
        if file.suffix in ('.bin','.elf'):archive.add(file,arcname=str(file.relative_to(ROOT)))
with tarfile.open(backup) as archive:
    if not any(n.endswith('/firmware.bin') for n in archive.getnames()):raise RuntimeError('No original firmware image in backup')
for path in ['firmware/mirs_esp_pio/src/main.cpp','firmware/mirs_esp_pio/include/hardware_config.hpp','firmware/mirs_esp_pio/include/open_loop_control.hpp']:
    shutil.copy2(HERE/'candidate'/path,ROOT/path)
print('Original sources and firmware images saved: '+str(backup),flush=True)
import os
env=dict(os.environ,PLATFORMIO_CORE_DIR=str(ROOT/'tools/pio-core'))
with (HERE/'platformio-build.log').open('w') as log:
    subprocess.run([str(ROOT/'tools/pio-env/bin/pio'),'run','-e','esp32dev'],cwd=ROOT/'firmware/mirs_esp_pio',env=env,stdout=log,stderr=subprocess.STDOUT,check=True)
print('Firmware build succeeded; no upload performed',flush=True)
