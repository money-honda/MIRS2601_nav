"""Add the standalone web service; leave all running ROS processes untouched."""
import datetime
import hashlib
import json
from pathlib import Path
import py_compile
import subprocess
import sys
import zipfile

ROOT = Path('/home/mirs2601/mirs260x_migration')
PACKAGE = Path(__file__).with_name('package.zip')
MANIFEST = json.loads(Path(__file__).with_name('manifest.json').read_text())
EXPECTED_MAKEFILE = '9601fbab49851993d9fca701ba987e721511a9929e9f24009ed335829e04a43a'
UNIT = Path.home() / '.config/systemd/user/mirs-map-web.service'


def run(*args, **kwargs):
    return subprocess.run(args, check=True, text=True, **kwargs)


def main():
    old = (ROOT / 'Makefile').read_bytes()
    if hashlib.sha256(old).hexdigest() != EXPECTED_MAKEFILE:
        raise RuntimeError('Makefile changed since inspection; review before applying')
    if UNIT.exists() or (ROOT / 'tools/map_web').exists():
        raise RuntimeError('A map-web installation already exists; will not overwrite it')
    with zipfile.ZipFile(PACKAGE) as archive:
        if set(archive.namelist()) != set(MANIFEST['files']):
            raise RuntimeError('Unexpected archive paths')
        contents = {name: archive.read(name) for name in archive.namelist()}
    for name, data in contents.items():
        if not name.startswith('tools/map_web/') or '..' in Path(name).parts or hashlib.sha256(data).hexdigest() != MANIFEST['files'][name]:
            raise RuntimeError('Package validation failed: ' + name)
    stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
    backup = ROOT / 'backups' / f'before-pi-map-web-{stamp}.zip'
    backup.parent.mkdir(exist_ok=True)
    with zipfile.ZipFile(backup, 'w') as archive:
        archive.writestr('Makefile', old)
    for name, data in contents.items():
        target = ROOT / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data)
        if target.suffix == '.py':
            py_compile.compile(str(target), doraise=True)
    run(sys.executable, '-m', 'unittest', 'discover', '-s', str(ROOT / 'tools/map_web'), '-p', 'test_*.py', cwd=ROOT, timeout=40)
    unit = f'''[Unit]
Description=MIRS Pi map and navigation web UI

[Service]
Type=simple
WorkingDirectory={ROOT}
ExecStart=/usr/bin/python3 {ROOT}/tools/map_web/pi_map_web.py
Environment=MIRS_DISABLE_WSL_RECOVERY=1
Restart=on-failure
RestartSec=3
NoNewPrivileges=true
UMask=0077
Nice=5

[Install]
WantedBy=default.target
'''
    addition = '''
# Pi-hosted map UI: no PC relay required. Does not start robot motion.
.PHONY: web web-info web-stop web-status
web:
\t@systemctl --user start mirs-map-web.service
\t@python3 tools/map_web/pi_map_web.py --info
web-info:
\t@python3 tools/map_web/pi_map_web.py --info
web-stop:
\t@systemctl --user stop mirs-map-web.service
web-status:
\t@systemctl --user status mirs-map-web.service --no-pager
'''
    UNIT.parent.mkdir(parents=True, exist_ok=True)
    UNIT.write_text(unit)
    (ROOT / 'Makefile').write_bytes(old + addition.encode())
    try:
        run('systemctl', '--user', 'daemon-reload')
        run('systemctl', '--user', 'enable', '--now', 'mirs-map-web.service')
        run('systemctl', '--user', 'is-active', '--quiet', 'mirs-map-web.service')
    except Exception:
        subprocess.run(['systemctl', '--user', 'disable', '--now', 'mirs-map-web.service'], check=False)
        (ROOT / 'Makefile').write_bytes(old)
        raise
    result = {'installed_at': datetime.datetime.now(datetime.timezone.utc).isoformat(), 'backup': str(backup),
              'files': MANIFEST['files'], 'makefile_sha256': hashlib.sha256((ROOT / 'Makefile').read_bytes()).hexdigest(),
              'unit': str(UNIT), 'unit_sha256': hashlib.sha256(UNIT.read_bytes()).hexdigest(),
              'ros_restarted': False, 'motion_requested': False}
    (ROOT / 'logs/map-web-install-20261102.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
