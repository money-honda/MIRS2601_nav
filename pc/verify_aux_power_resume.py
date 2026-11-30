import json
import subprocess
import time
from pathlib import Path

root = Path('/home/mirs2601/mirs260x_migration/logs')
metadata = json.loads((root/'lidar-aux-power-20261011-current.json').read_text())
args = ['journalctl','-k','--no-pager','-o','json']
if metadata['kernel_cursor']:
    args += ['--after-cursor', metadata['kernel_cursor']]
else:
    args += ['--since','@'+str(int(metadata['started_unix']))]
result = subprocess.run(args,capture_output=True,text=True,check=True)
events = [json.loads(line) for line in result.stdout.splitlines() if line.startswith('{')]
events = [row for row in events if int(row.get('__REALTIME_TIMESTAMP','0'))/1e6 >= metadata['started_unix']]
usb_power = [row.get('MESSAGE','') for row in events if any(term in row.get('MESSAGE','').lower() for term in ('usb','cp210','voltage','over-current'))]
report = {'metadata':metadata,'elapsed_since_start_s':time.time()-metadata['started_unix'],
          'new_usb_power_events':usb_power,
          'new_disconnect_count':sum('disconnect' in message.lower() for message in usb_power),
          'new_over_current_count':sum('over-current' in message.lower() for message in usb_power),
          'log_tail':Path(metadata['log']).read_text(errors='replace')[-1800:]}
saved = root/('aux-power-verification-20261011-'+time.strftime('%H%M%S')+'.json')
saved.write_text(json.dumps(report,indent=2))
print(json.dumps({'saved':str(saved),**report}))
