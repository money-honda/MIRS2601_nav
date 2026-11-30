import json
import os
import signal
import subprocess
import time
from pathlib import Path

pid = 3374
proc = Path('/proc') / str(pid)
expected = '/home/mirs2601/mirs260x_migration/install/sllidar_ros2/lib/sllidar_ros2/sllidar_node'
if proc.exists():
    args = (proc / 'cmdline').read_bytes().split(b'\0')
    if args[0].decode() != expected:
        raise RuntimeError('PID does not match the observed LiDAR executable')
    old_serial_fds = []
    for fd in (proc / 'fd').iterdir():
        try:
            target = os.readlink(fd)
            if '/dev/ttyUSB' in target:
                old_serial_fds.append(target)
        except OSError:
            pass
    os.kill(pid, signal.SIGINT)
    for _ in range(20):
        if not proc.exists():
            break
        time.sleep(0.25)
    if proc.exists():
        raise RuntimeError('LiDAR has not exited after SIGINT; no duplicate started')
else:
    old_serial_fds = []
port = '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_467ff0fae9766644a3df8de4a4e8cc7b-if00-port0'
if not Path(port).exists():
    raise RuntimeError('LiDAR serial device missing')
log = '/home/mirs2601/mirs260x_migration/logs/lidar-reconnect-20261011-' + time.strftime('%H%M%S') + '.log'
with open(log, 'ab', buffering=0) as output:
    child = subprocess.Popen(['ros2', 'run', 'sllidar_ros2', 'sllidar_node', '--ros-args',
                              '-p', 'serial_port:='+port, '-p', 'serial_baudrate:=256000',
                              '-p', 'frame_id:=laser', '-p', 'inverted:=false',
                              '-p', 'angle_compensate:=true'],
                             stdin=subprocess.DEVNULL, stdout=output, stderr=subprocess.STDOUT,
                             start_new_session=True)
time.sleep(3)
print(json.dumps({'old_serial_fds': old_serial_fds, 'port_now':str(Path(port).resolve()),
                  'wrapper_pid':child.pid, 'exit_code': child.poll(), 'log': log,
                  'log_tail': Path(log).read_text(errors='replace')[-1800:]}))
