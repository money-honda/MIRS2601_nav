import json
import subprocess
from pathlib import Path

report = {'device_tree_power': {}, 'boot_power_settings': [], 'usb_over_current_counts': {}}
power_root = Path('/proc/device-tree/chosen/power')
if power_root.exists():
    for path in power_root.iterdir():
        if path.is_file():
            data = path.read_bytes()
            report['device_tree_power'][path.name] = {'hex': data.hex(), 'u32': int.from_bytes(data, 'big') if len(data)==4 else None}
config = Path('/boot/firmware/config.txt')
if config.exists():
    report['boot_power_settings'] = [line for line in config.read_text().splitlines() if any(term in line.lower() for term in ('usb_max_current', 'psu_max_current', 'force_turbo', 'over_voltage'))]
for path in Path('/sys/bus/usb/devices').glob('*/over_current_count'):
    try:
        report['usb_over_current_counts'][str(path)] = path.read_text().strip()
    except OSError:
        pass
kernel = subprocess.run(['journalctl', '-k', '--since', '2026-10-11 17:29:00', '--no-pager'], capture_output=True, text=True)
report['recent_power_usb_events'] = [line for line in kernel.stdout.splitlines() if any(word in line.lower() for word in ('disconnect', 'over-current', 'voltage', 'current limit'))]
print(json.dumps(report))
