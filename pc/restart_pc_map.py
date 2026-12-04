import os, signal, time
from pathlib import Path
targets = []
for proc in Path('/proc').iterdir():
    if not proc.name.isdigit():
        continue
    try:
        args = [x.decode() for x in (proc / 'cmdline').read_bytes().split(b'\0') if x]
        if args in [['python3', '/home/money/lidar-pc-view/map_ssh_republish.py'], ['bash', '/home/money/lidar-pc-view/start-map-view.sh'], ['rviz2', '-d', '/home/money/lidar-pc-view/mapping.rviz']] or (args and args[0] == 'ssh' and args[-1].endswith('python3 /home/mirs2601/mirs260x_migration/tools/map_ssh_stream.py')):
            targets.append(int(proc.name))
    except (OSError, UnicodeError):
        pass
for pid in targets:
    try:
        os.kill(pid, signal.SIGTERM)
    except ProcessLookupError:
        pass
time.sleep(1)
print('stopped', targets, flush=True)
exec(Path('/home/money/lidar-pc-view/launch_map_pc.py').read_text())
