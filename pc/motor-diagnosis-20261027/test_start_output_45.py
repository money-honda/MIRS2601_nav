"""Only run after explicit operator approval: temporary 0.15m/s, then restore."""
from pathlib import Path
import json,math,re,subprocess,sys,urllib.request
ROOT=Path('/home/mirs2601/mirs260x_migration');HERE=ROOT/'updates/motor-diagnosis-20261027'
sys.path.insert(0,str(ROOT/'tools'))
from live_view_recovery import require_idle

def request(op,data=None):
    req=urllib.request.Request('http://127.0.0.1:8767/'+op,data=None if data is None else json.dumps(data).encode(),
        headers={} if data is None else {'Content-Type':'application/json'})
    with urllib.request.urlopen(req,timeout=2) as r:return json.load(r)

cfg=ROOT/'tools/motion_settings.py';original=cfg.read_bytes();changed=False;record={}
require_idle(ROOT)
state=request('status')
assert state['min_linear_speed_mps']==.1 and state['max_linear_speed_mps']==.1
assert state['obstacle_stop_enabled'] is False and state['motion_settings_match']
source=original.decode('utf-8')
source,n=re.subn(r'^MIN_LINEAR_SPEED\s*=.*$','MIN_LINEAR_SPEED = 0.15',source,flags=re.M);assert n==1
source,n=re.subn(r'^MAX_LINEAR_SPEED\s*=.*$','MAX_LINEAR_SPEED = 0.15',source,flags=re.M);assert n==1
compile(source,str(cfg),'exec')
trial=(HERE/'straight_three_seconds.py').read_text()
assert "state['max_linear_speed_mps']<=.1" in trial
trial=trial.replace("state['max_linear_speed_mps']<=.1","state['max_linear_speed_mps']<=.15")
trial=trial.replace("straight-trial-","straight45-trial-").replace('same output settings.','temporary 0.15m/s request; expected PWM 45/43.')
trial_file=HERE/'straight_output45_three_seconds.py';trial_file.write_text(trial);compile(trial,str(trial_file),'exec')
try:
    changed=True;cfg.write_text(source)
    subprocess.run(['bash','tools/mirs-command.sh','reload-motion'],cwd=ROOT,check=True,timeout=35)
    record['temporary_settings']={'min':.15,'max':.15,'expected_pwm':[45.,43.5]}
    subprocess.run(['python3',str(trial_file)],check=True,timeout=20)
finally:
    if changed:
        record['stop_before_restore']=request('stop',{})
        cfg.write_bytes(original)
        subprocess.run(['bash','tools/mirs-command.sh','reload-motion'],cwd=ROOT,check=True,timeout=35)
    final=request('status');record['final']=final
    assert not final['active'] and final['min_linear_speed_mps']==.1 and final['max_linear_speed_mps']==.1
    assert final['motion_settings_match']
    (HERE/'output45-restoration.json').write_text(json.dumps(record,ensure_ascii=False,indent=2))
    print('Temporary test ended; original 0.10/0.10 settings restored; idle.',flush=True)
