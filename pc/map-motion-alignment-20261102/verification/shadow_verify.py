from pathlib import Path
import subprocess,sys,os,time,json,urllib.request
p=Path(__file__).resolve().parent
code="""import sys
sys.path[:0]=[sys.argv[1],sys.argv[2]]
import live_map_http as app
create=app.rclpy.create_node
app.rclpy.create_node=lambda name:create('map_motion_overlay_shadow')
server=app.ThreadingHTTPServer
app.ThreadingHTTPServer=lambda addr,handler:server(('127.0.0.1',18768),handler)
app.main()
"""
env=os.environ.copy();env.update(ROS_DOMAIN_ID='90',RMW_IMPLEMENTATION='rmw_fastrtps_cpp',FASTRTPS_DEFAULT_PROFILES_FILE=str(Path.cwd()/'tools/lidar-tailscale/fastdds.xml'))
log=(p/'shadow.log').open('w');child=subprocess.Popen([sys.executable,'-c',code,str(p/'candidate/tools'),str(Path.cwd()/'tools')],env=env,stdout=log,stderr=subprocess.STDOUT)
start=time.monotonic();samples=[];seen=set();first=None
try:
 while time.monotonic()-start<15 and len(samples)<10:
  try:
   d=json.load(urllib.request.urlopen('http://127.0.0.1:18768/state',timeout=.5));s=d.get('scan_in_map')
   if s:
    stamp=(s['header']['stamp']['sec'],s['header']['stamp']['nanosec'])
    if stamp not in seen:
     seen.add(stamp);first=first or time.monotonic()-start
     samples.append({'method':s['method'],'points':len(s['points']),'age_s':d['server_time']-stamp[0]-stamp[1]*1e-9})
  except OSError:pass
  if child.poll() is not None:raise RuntimeError('Shadow exporter stopped')
  time.sleep(.25)
 result={'passed':len(samples)>=10 and all(s['method']=='tf_motion_compensated' and s['age_s']<.6 for s in samples),'first_projection_after_s':first,'samples':samples}
 (p/'shadow-result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result));assert result['passed']
finally:
 child.terminate()
 try:child.wait(timeout=4)
 except subprocess.TimeoutExpired:child.kill();child.wait()
 log.close()
