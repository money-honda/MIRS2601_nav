import subprocess
import os
from pathlib import Path
root = Path('/home/money/lidar-pc-view')
navigation_helpers={'__name__':'navigation_tunnel'}
exec((root/'start-navigation-tunnel.py').read_text(),navigation_helpers)
navigation_helpers['ensure_tunnel']()
for name, args in [('map-relay.log', ['bash', str(root / 'start-map-view.sh')])]:
    pattern = '^python3 /home/money/lidar-pc-view/map_ssh_republish.py$' if name == 'map-relay.log' else '^rviz2 -d /home/money/lidar-pc-view/mapping.rviz$'
    if subprocess.run(['pgrep', '-f', pattern], stdout=subprocess.DEVNULL).returncode == 0:
        print(name, 'already running', flush=True)
        continue
    environment = os.environ.copy()
    if name == 'map-rviz.log':
        environment['LIBGL_ALWAYS_SOFTWARE'] = '1'
    with (root / name).open('w') as output:
        process = subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=output, stderr=subprocess.STDOUT, start_new_session=True, env=environment)
        print(name, process.pid, flush=True)
