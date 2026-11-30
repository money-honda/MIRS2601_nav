import json
import subprocess
import time
from pathlib import Path

expected = b'/home/mirs2601/mirs260x_migration/install/sllidar_ros2/lib/sllidar_ros2/sllidar_node'
for proc in Path('/proc').iterdir():
    if proc.name.isdigit():
        try:
            if (proc/'cmdline').read_bytes().split(b'\0')[0] == expected:
                raise RuntimeError('Existing LiDAR node; duplicate startup prevented')
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            pass
port = '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_467ff0fae9766644a3df8de4a4e8cc7b-if00-port0'
if not Path(port).exists():
    raise RuntimeError('LiDAR serial device missing')
root = Path('/home/mirs2601/mirs260x_migration/logs')
started = time.time()
journal = subprocess.run(['journalctl','-k','-n','1','-o','json','--no-pager'],capture_output=True,text=True)
cursor = json.loads(journal.stdout.splitlines()[-1]).get('__CURSOR') if journal.stdout.strip() else None
log = root / ('lidar-aux-power-20261011-'+time.strftime('%H%M%S')+'.log')
with log.open('ab',buffering=0) as output:
    child = subprocess.Popen(['ros2','run','sllidar_ros2','sllidar_node','--ros-args',
                              '-p','serial_port:='+port,'-p','serial_baudrate:=256000',
                              '-p','frame_id:=laser','-p','inverted:=false','-p','angle_compensate:=true'],
                             stdin=subprocess.DEVNULL,stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
metadata = {'started_unix':started,'kernel_cursor':cursor,'wrapper_pid':child.pid,'log':str(log),'port':port,'port_at_start':str(Path(port).resolve())}
(root/'lidar-aux-power-20261011-current.json').write_text(json.dumps(metadata,indent=2))
time.sleep(3)
print(json.dumps({**metadata,'exit_code':child.poll(),'log_tail':log.read_text(errors='replace')[-1800:]}))
