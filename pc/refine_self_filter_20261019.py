"""Refine only the measured self-post profile; motor power must remain off."""
import importlib.util,json,hashlib,zipfile,shutil,os,signal,time,subprocess,sys,math
from pathlib import Path
ROOT=Path('/home/mirs2601/mirs260x_migration')
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
assert sys.argv[1:]==['--motor-power-disconnected']
assert os.environ.get('ROS_DOMAIN_ID')=='90' and not os.environ.get('MIRS_SELF_FILTER_CONFIG')
stage=ROOT/'updates/self-filter-final-20261019'
assert not stage.exists()
stage.mkdir()
with zipfile.ZipFile(ROOT/'updates/lidar-person-follow-self-filter-20261019.zip') as z:
 assert z.testzip() is None
 assert all(not Path(n).is_absolute() and '..' not in Path(n).parts for n in z.namelist())
 z.extractall(stage)
m=json.loads((stage/'self-filter-manifest.json').read_text())
assert m['version']=='lidar-person-follow-20261019-v10.1-self-filter-policy6'
for name,h in m['sha256'].items():assert digest(stage/name)==h,name
old=json.loads((ROOT/'tools/self-filter-installed-manifest.json').read_text())
for name in old['install_files']:assert digest(ROOT/'tools'/name)==old['sha256'][name],name
for name,h in m['sha256'].items():
 if name not in ('self_filter_config.json','SELF_FILTER.md','build_self_filter_update.py'):
  assert h==old['sha256'][name],name
tested=ROOT/'updates/self-filter-test-20261019'
assert digest(tested/'self_filter_config.json')==m['sha256']['self_filter_config.json']
for name,count in [('self-pure-refined.log',9),('self-callback-refined.log',6)]:
 log=(tested/name).read_text();assert 'OK' in log and f'Ran {count} tests' in log and 'FAILED' not in log
assert (tested/'self-ros-refined.log').read_text().count('PASS domain92:')==4
sys.path.insert(0,str(stage))
from self_filter_model import load_model
model=load_model(stage/'self_filter_config.json');scans=json.loads((ROOT/'logs/self-filter-post-raw-20261019.json').read_text())
assert len(scans)>=100
outside=[];masked=[]
for s in scans:
 ranges=[math.nan if v is None else v for v in s['ranges']]
 values,indices,counts=model.filter(ranges,s['angle_min'],s['angle_increment'],s['range_min'],s['range_max']);masked.append(len(indices))
 for i,d in enumerate(ranges):
  if not math.isfinite(d):continue
  a=s['angle_min']+i*s['angle_increment']+model.laser[2]
  x=model.laser[0]+d*math.cos(a);y=model.laser[1]+d*math.sin(a)
  if .20<x<.29 and .09<abs(y)<.19 and i not in indices:outside.append([x,y])
assert not outside
spec=importlib.util.spec_from_file_location('installer_helpers',ROOT/'updates/apply_self_filter_20261019.py')
helper=importlib.util.module_from_spec(spec);spec.loader.exec_module(helper)
stationary=helper.stationary_check();info=helper.process_info()
map_nodes=[p for p,d in info.items() if Path(d['args'][0]).name=='async_slam_toolbox_node']
assert len(map_nodes)==1
group=info[map_nodes[0]]['group']
assert group!=os.getpgrp() and group in info and any('mapping-y-forward.launch.py' in a for a in info[group]['args'])
scripts={'front_obstacle_stop.py','pin_navigation.py','run_person_approach.py','scan_self_filter.py'}
singles=[p for p,d in info.items() if any(Path(a).name in scripts for a in d['args'][1:4])]
assert len(singles)==4,(singles,info)
members=[p for p,d in info.items() if d['group']==group]
backup=ROOT/'backups'/('self-filter-refined-'+time.strftime('%Y%m%d-%H%M%S'));backup.mkdir()
for name in ('self_filter_config.json','SELF_FILTER.md','self-filter-installed-manifest.json'):
 shutil.copy2(ROOT/'tools'/name,backup/name)
(backup/'before.json').write_text(json.dumps({'stationary':stationary,'map_group':info[group],'stopped':{p:info[p] for p in singles}},indent=2))
print('REFINED_PROFILE_VERIFIED',len(scans),'scans; backup',backup,flush=True)
for p in singles:os.kill(p,signal.SIGINT)
os.killpg(group,signal.SIGINT)
deadline=time.monotonic()+10
while time.monotonic()<deadline and any(helper.alive(p) for p in singles+members):time.sleep(.1)
assert not any(helper.alive(p) for p in singles+members),'Old processes did not stop'
for name in ('self_filter_config.json','SELF_FILTER.md'):shutil.copy2(stage/name,ROOT/'tools'/name)
for name in m['install_files']:assert digest(ROOT/'tools'/name)==m['sha256'][name],name
for name in m['sha256']:
 if name.startswith('person_approach/'):assert digest(ROOT/'tools'/name)==m['sha256'][name],name
for name in ('tools/self-filter-installed-manifest.json','tools/person_approach/lidar-follow-installed-manifest.json'):
 (ROOT/name).write_text(json.dumps(m,indent=2))
verification={'passed':True,'version':m['version'],'profile_sha256':model.digest,'stationary_raw_scans_replayed':len(scans),'residual_post_hits':len(outside),'masked_range':[min(masked),max(masked)],'tests':['pure9','ROS callbacks6','ROS integration4'],'unchanged_previous_regressions':'person pure65 pass1 skip, control20, ROS scenarios7; source unchanged'}
(stage/'verification.json').write_text(json.dumps(verification,indent=2))
with (ROOT/'logs/self-filter-refined-startup-20261019.log').open('wb') as out:
 r=subprocess.run(['bash','tools/mirs-command.sh','up'],cwd=ROOT,stdout=out,stderr=subprocess.STDOUT,timeout=65)
assert r.returncode==0
with (ROOT/'logs/lidar-follow-preview-self-filter-20261019.log').open('ab') as out:
 p=subprocess.Popen(['/usr/bin/python3','-u','tools/person_approach/run_person_approach.py','lidar-node'],cwd=ROOT,stdin=subprocess.DEVNULL,stdout=out,stderr=subprocess.STDOUT,start_new_session=True)
result={'version':m['version'],'backup':str(backup),'preview_pid':p.pid,'motion_enabled':False,'arm_called':False,'verification':verification}
(ROOT/'logs/self-filter-refined-20261019.json').write_text(json.dumps(result,indent=2))
print('REFINED_PROFILE_INSTALLED',json.dumps(result),flush=True)

