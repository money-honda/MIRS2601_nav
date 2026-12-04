"""Read-only map-position endpoint measurements; never starts or stops motion."""
import argparse,datetime,json,math,statistics,time,urllib.request
from pathlib import Path
ROOT=Path(__file__).resolve().parent
URL='http://127.0.0.1:8767/status'
def get(url):
 with urllib.request.urlopen(url,timeout=2) as f:return json.load(f)
def identity():
 processes=[]
 for p in Path('/proc').iterdir():
  if not p.name.isdecimal():continue
  try:
   cmd=(p/'cmdline').read_bytes().replace(b'\0',b' ').decode(errors='replace')
   if '/slam_toolbox/async_slam_toolbox_node' in cmd:
    processes.append({'pid':int(p.name),'started_ticks':(p/'stat').read_text().split()[21]})
  except OSError:pass
 return {'boot_id':Path('/proc/sys/kernel/random/boot_id').read_text().strip(),'slam':processes}
def capture(label):
 result={'label':label,'identity':identity(),'samples':[],'captured_at':datetime.datetime.now().isoformat(),'motor_power_off_confirmed_by_user':True}
 began=time.monotonic()
 while time.monotonic()-began<5.:
  tick=time.monotonic();s=get(URL)
  if s.get('active') is not False:raise RuntimeError('Navigation is active; no measurement captured')
  pose=s.get('pose');valid=(pose and all(math.isfinite(pose[k]) for k in ('x','y','a')) and
      0<=time.time()-s.get('updated_at',0)<.6 and
      0<=s.get('pose_tf_age_s',99)<.5 and 0<=s.get('slam_pose_received_age_s',99)<2.5)
  if valid:result['samples'].append({'at':time.time(),'pose':pose,'tf_age':s['pose_tf_age_s'],'slam_received_age':s['slam_pose_received_age_s']})
  time.sleep(max(0.,.1-(time.monotonic()-tick)))
 samples=result['samples']
 if len(samples)<20 or samples[-1]['at']-samples[0]['at']<2.:raise RuntimeError('Insufficient fresh map position samples')
 # Use the last three seconds, after the initial stationary settling period.
 samples=[s for s in samples if s['at']>=result['samples'][-1]['at']-3.]
 x=statistics.median(s['pose']['x'] for s in samples);y=statistics.median(s['pose']['y'] for s in samples)
 a=math.atan2(sum(math.sin(s['pose']['a']) for s in samples),sum(math.cos(s['pose']['a']) for s in samples))
 result['position']={'x':x,'y':y,'a':a}
 result['sample_count']=len(samples)
 result['max_scatter_m']=max(math.hypot(s['pose']['x']-x,s['pose']['y']-y) for s in samples)
 result['heading_spread_deg']=max(abs(math.atan2(math.sin(s['pose']['a']-a),math.cos(s['pose']['a']-a))) for s in samples)*180/math.pi
 result['stationary_enough']=result['max_scatter_m']<=.03 and result['heading_spread_deg']<=2.
 try:
  info=get('http://127.0.0.1:8768/state')['map']['info'];result['map_load_time']=info.get('map_load_time');result['resolution_m']=info.get('resolution')
 except Exception as e:result['map_metadata_error']=str(e)
 target=ROOT/(label+'.json')
 if target.exists():raise RuntimeError('Do not overwrite an existing endpoint')
 target.write_text(json.dumps(result,ensure_ascii=False,indent=2))
 print(json.dumps({k:v for k,v in result.items() if k!='samples'},ensure_ascii=False,indent=2))
def compare(measured):
 if not math.isfinite(measured) or measured<=0:raise ValueError('Measured distance must be positive')
 a=json.loads((ROOT/'before.json').read_text());b=json.loads((ROOT/'after.json').read_text())
 if a['identity']!=b['identity']:raise RuntimeError('SLAM process or Pi boot changed between endpoints')
 if a.get('map_load_time') is not None and b.get('map_load_time') is not None and a['map_load_time']!=b['map_load_time']:raise RuntimeError('Map session changed between endpoints')
 p,q=a['position'],b['position'];dx,dy=q['x']-p['x'],q['y']-p['y'];d=math.hypot(dx,dy)
 result={'measured_distance_m':measured,'map_displacement_m':d,'error_m':d-measured,'error_percent':100*(d/measured-1),
  'forward_displacement_m':math.cos(p['a'])*dx+math.sin(p['a'])*dy,'lateral_displacement_m':-math.sin(p['a'])*dx+math.cos(p['a'])*dy,
  'heading_change_deg':math.degrees(math.atan2(math.sin(q['a']-p['a']),math.cos(q['a']-p['a']))),
  'endpoint_scatter_m':[a['max_scatter_m'],b['max_scatter_m']],'stationary_endpoints':a['stationary_enough'] and b['stationary_enough'],
  'motion_command_sent':False,'note':'Single hand-push trial; no physical speed or scale calibration inferred.'}
 (ROOT/'comparison.json').write_text(json.dumps(result,ensure_ascii=False,indent=2));print(json.dumps(result,ensure_ascii=False,indent=2))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('operation',choices=['before','after','compare']);p.add_argument('--distance',type=float,default=1.);args=p.parse_args()
 if args.operation=='compare':compare(args.distance)
 else:capture(args.operation)
