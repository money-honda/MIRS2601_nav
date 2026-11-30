"""Poll the SSH loopback export without ROS/WSL; preserve observation age."""
import gzip,json,time,urllib.request
from pathlib import Path
ROOT=Path(__file__).resolve().parent
MAX_BYTES=32*1024*1024
def normalize(state,now):
 remote=state.pop('server_time')
 for key in ('received_at','map_received_at','scan_received_at','scan_in_map_received_at'):
  value=state.get(key,0)
  state[key]=now-max(0,remote-value) if value else 0
 return state
def main():
 last_error=None;last_stamp=None
 while True:
  begin=time.monotonic()
  try:
   req=urllib.request.Request('http://127.0.0.1:8768/state',headers={'Accept-Encoding':'gzip'})
   with urllib.request.urlopen(req,timeout=2) as response:
    raw=response.read(MAX_BYTES+1)
    if len(raw)>MAX_BYTES:raise ValueError('Map response exceeds limit')
    if response.headers.get('Content-Encoding')=='gzip':raw=gzip.decompress(raw)
    if len(raw)>MAX_BYTES:raise ValueError('Map payload exceeds limit')
   state=normalize(json.loads(raw),time.time())
   if state.get('map') is not None and not isinstance(state['map'].get('data'),list):raise ValueError('Invalid map')
   target=ROOT/'live-map-state.json';temporary=ROOT/'live-map-state.native.tmp'
   temporary.write_text(json.dumps(state,allow_nan=False,separators=(',',':')),encoding='utf-8')
   temporary.replace(target)
   if last_error is not None or last_stamp is None:print('Map relay connected',flush=True)
   last_error=None;last_stamp=state['received_at']
  except (OSError,ValueError,KeyError) as error:
   if str(error)!=last_error:print('Waiting for map connection: '+str(error),flush=True)
   last_error=str(error)
  time.sleep(max(.05,.5-(time.monotonic()-begin)))
if __name__=='__main__':main()
