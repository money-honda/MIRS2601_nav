"""Change the requested upper speed only; reload idle nodes, never drive."""
from pathlib import Path
import hashlib,json,re,subprocess,sys,urllib.request,zipfile
ROOT=Path('/home/mirs2601/mirs260x_migration');HERE=ROOT/'updates/speed-limit-20261029'
sys.path.insert(0,str(ROOT/'tools'))
from reload_motion import wait_zero_output
with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=3) as r:before=json.load(r)
assert before['active'] is False,'Stop navigation before changing the speed limit'
wait_zero_output()
path=ROOT/'tools/motion_settings.py';original=path.read_bytes()
baseline=json.loads((HERE/'baseline.json').read_text()) if (HERE/'baseline.json').exists() else None
if baseline:assert hashlib.sha256(original).hexdigest()==baseline['tools/motion_settings.py']
updated,count=re.subn(rb'(?m)^MAX_LINEAR_SPEED[ \t]*=[ \t]*[0-9.]+',b'MAX_LINEAR_SPEED = 0.20',original)
assert count==1 and updated!=original
compile(updated,str(path),'exec')
backup=ROOT/'backups/before-speed-limit-20261029.zip'
if backup.exists():raise RuntimeError('Backup exists; inspect before retrying')
with zipfile.ZipFile(backup,'w',zipfile.ZIP_DEFLATED) as z:z.writestr('tools/motion_settings.py',original)
temp=path.with_name(path.name+'.speed-new');temp.write_bytes(updated);temp.replace(path)
check="import sys;sys.path.insert(0,'tools');import motion_settings as s;import navigation_policy as p;assert s.MIN_LINEAR_SPEED==.1 and s.MAX_LINEAR_SPEED==.2;assert p.guarded_linear(1.,0.,None)==.2;assert p.guarded_linear(0.,0.,None)==0.;assert p.guarded_linear(-.1,0.,None)==0.;print(s.SETTINGS)"
subprocess.run(['python3','-c',check],cwd=ROOT,check=True)
subprocess.run(['bash','tools/mirs-command.sh','reload-motion'],cwd=ROOT,check=True)
wait_zero_output()
with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=3) as r:after=json.load(r)
assert after['active'] is False and after['max_linear_speed_mps']==.2 and after['min_linear_speed_mps']==.1
assert after['motion_settings_match'] is True
assert after['obstacle_stop_enabled']==before['obstacle_stop_enabled']
assert after['encoder_enabled']==before['encoder_enabled'] and after['reverse_enabled']==before['reverse_enabled']
result={'before':before,'after':after,'zero_output_verified':True,'motion_requested':False,
        'settings_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),'firmware_changed':False,
        'firmware_pwm_limit':60,'predicted_straight_pwm_at_max':[60.,58.]}
(HERE/'applied.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
with zipfile.ZipFile(HERE/'result.zip','w',zipfile.ZIP_DEFLATED) as z:
    z.write(path,'tools/motion_settings.py');z.write(HERE/'applied.json','applied.json')
    z.write(HERE/'before.zip','before.zip');z.write(backup,'before-speed-limit-20261029.zip')
print('Upper speed 0.10 -> 0.20, minimum 0.10 unchanged; settings agree; output zero; no drive.',flush=True)
