"""Check missing idle navigation and failed preparation channel; never drive."""
from pathlib import Path
import json,os,select,subprocess,sys,tempfile,time
ROOT=Path('/home/mirs2601/mirs260x_migration');HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'tools'))
import mirs_command as command
from live_view_recovery import require_idle,stop_owned
require_idle(ROOT)
before={k:command.processes(exe) for k,exe in command.EXECUTABLES.items()}
nav=before['nav'];assert len(nav)==1
stop_owned(nav[0],ROOT/'tools/pin_navigation.py',True)
subprocess.run(['bash','tools/mirs-command.sh','prepare-view'],cwd=ROOT,check=True)
after={k:command.processes(exe) for k,exe in command.EXECUTABLES.items()}
for key in ('lidar','filter','agent','map','guard'):assert before[key]==after[key],key
assert len(after['nav'])==1 and before['nav']!=after['nav']
require_idle(ROOT)
result={'missing_nav_started':True,'map_and_sensor_pids_preserved':True,'before':before,'after':after,
        'motion_requested':False,'map_reset':False}
with tempfile.TemporaryDirectory(prefix='view-session-check-') as tmp:
    root=Path(tmp);(root/'tools').mkdir()
    (root/'tools/mirs-command.sh').write_text('#!/bin/sh\nexit 1\n')
    code='import sys;from pathlib import Path;sys.path.insert(0,'+repr(str(ROOT/'tools'))+');from view_startup import run_view_session;run_view_session(Path('+repr(tmp)+'),attempts=1)'
    log=(HERE/'failed-preparation-session.log').open('w')
    child=subprocess.Popen(['python3','-c',code],stdin=subprocess.PIPE,stdout=log,stderr=subprocess.STDOUT)
    try:
        deadline=time.monotonic()+5
        while time.monotonic()<deadline:
            if '接続を保持しています' in (HERE/'failed-preparation-session.log').read_text():break
            time.sleep(.1)
        else:raise RuntimeError('Session did not reach hold phase')
        assert child.poll() is None
        result['failed_preparation_keeps_channel']=True
        child.stdin.close();assert child.wait(timeout=5)==0
        result['channel_eof_exits_without_orphan']=True
    finally:
        if child.poll() is None:child.terminate();child.wait(timeout=5)
        log.close()
(HERE/'integration-result.json').write_text(json.dumps(result,indent=2))
print(json.dumps(result),flush=True)
