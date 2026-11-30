"""Start only this project's read-only map exporter; no motion commands."""
import json,subprocess,time,urllib.request
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent
def ready():
 try:
  with urllib.request.urlopen('http://127.0.0.1:8768/state',timeout=1) as response:state=json.load(response)
  if state.get('server_name')!='live_map_http_readonly':raise RuntimeError('Port 8768 belongs to another service')
  return True
 except OSError:return False
if ready():print('Read-only map export already running')
else:
 command='source /opt/ros/jazzy/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=90 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/tools/lidar-tailscale/fastdds.xml"; exec python3 tools/live_map_http.py'
 with (ROOT/'logs/live-map-http.log').open('a') as log:
  process=subprocess.Popen(['bash','-c',command],cwd=ROOT,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
 (ROOT/'logs/live-map-http.pid').write_text(str(process.pid))
 until=time.monotonic()+8
 while not ready():
  if process.poll() is not None:raise RuntimeError('Map exporter stopped; see logs/live-map-http.log')
  if time.monotonic()>until:raise RuntimeError('Map exporter startup timed out')
  time.sleep(.2)
 print('Read-only map export started, PID',process.pid)
