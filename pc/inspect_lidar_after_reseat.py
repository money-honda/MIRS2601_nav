import json
import subprocess
from pathlib import Path

root = Path('/home/mirs2601/mirs260x_migration')
processes = subprocess.run(['ps', '-eo', 'pid,etime,args'], capture_output=True, text=True).stdout
report = {'processes': [line for line in processes.splitlines() if any(name in line for name in ('sllidar_node', 'micro_ros_agent', 'odometry_publisher', 'slam_toolbox', 'lidar_ssh_stream.py'))],
          'serial_devices': {str(p): str(p.resolve()) for p in Path('/dev/serial/by-id').glob('*')}, 'log_tails': {}}
for name in ('lidar-resume-20261011.log', 'agent-resume-20261011.log', 'slam-resume-20261011.log'):
    path = root / 'logs' / name
    report['log_tails'][name] = path.read_text(errors='replace')[-3000:] if path.exists() else 'missing'
journal = subprocess.run(['journalctl', '-k', '-n', '100', '--no-pager'], capture_output=True, text=True)
report['kernel_usb_tail'] = [line for line in journal.stdout.splitlines() if any(word in line.lower() for word in ('usb', 'cp210', 'voltage'))][-20:]
print(json.dumps(report))
