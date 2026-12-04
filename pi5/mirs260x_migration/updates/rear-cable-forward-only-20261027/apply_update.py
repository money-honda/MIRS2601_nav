"""Install rear cable exclusion and forward-only policy while stationary."""
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import urllib.request
import zipfile

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
NAMES=('self_filter_model.py','self_filter_config.json','scan_self_filter.py',
       'navigation_policy.py','pin_nav_core.py','pin_navigation.py','front_obstacle_stop.py')


def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def nav_status():
    with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=3) as response:
        state=json.load(response)
    assert state['active'] is False
    assert abs(state.get('requested_linear_mps',0.))<1e-9
    assert abs(state.get('requested_angular_rps',0.))<1e-9
    return state


def stationary():
    import rclpy
    from geometry_msgs.msg import Twist
    rclpy.init()
    node=rclpy.create_node('rear_cable_update_stationary_check')
    samples=[]
    sub=node.create_subscription(Twist,'/cmd_vel_safe',lambda m:samples.append((m.linear.x,m.angular.z)),10)
    started=time.monotonic()
    try:
        while time.monotonic()-started<12.:
            rclpy.spin_once(node,timeout_sec=.1)
            if time.monotonic()-started>=3. and len(samples)>=30:break
        publishers=node.count_publishers('/cmd_vel')
        assert publishers==0,('Unexpected motion publisher',publishers)
        assert len(samples)>=30 and all(abs(v)+abs(w)<1e-9 for v,w in samples),('Missing or nonzero stop output',len(samples),samples[-5:])
        return {'safe_samples':len(samples),'nonzero_samples':0,'raw_command_publishers':publishers}
    finally:
        node.destroy_node()
        rclpy.shutdown()


def owned(pid,path):
    try:
        args=(Path('/proc')/str(pid)/'cmdline').read_bytes().split(b'\0')
        return len(args)>1 and args[1]==os.fsencode(path)
    except FileNotFoundError:return False


def stop(pid,path):
    for sig in (signal.SIGINT,signal.SIGTERM):
        if owned(pid,path):os.kill(pid,sig)
        deadline=time.monotonic()+4
        while owned(pid,path) and time.monotonic()<deadline:time.sleep(.1)
    assert not owned(pid,path),('Process did not stop',pid,str(path))


def main():
    assert sys.argv[1:]==['--motor-power-disconnected']
    assert ROOT==Path('/home/mirs2601/mirs260x_migration')
    assert os.environ.get('ROS_DOMAIN_ID')=='90'
    assert not os.environ.get('MIRS_SELF_FILTER_CONFIG')
    manifest=json.loads((HERE/'manifest.json').read_text())
    for name,h in manifest['baseline'].items():assert digest(ROOT/'tools'/name)==h,('Current source changed',name)
    for name,h in manifest['candidate'].items():assert digest(HERE/'candidate'/name)==h,('Candidate changed',name)
    with (HERE/'pi-unit-tests-revision2.log').open('w') as output:
        subprocess.run(['python3','-m','unittest','discover','-s',str(HERE/'candidate'),'-p','test_*.py','-v'],
                       stdout=output,stderr=subprocess.STDOUT,check=True)
    subprocess.run(['python3',str(HERE/'ros_forward_guard_check.py')],check=True)
    before=nav_status()
    still=stationary()
    sys.path.insert(0,str(ROOT/'tools'))
    from mirs_command import processes,start,EXECUTABLES
    ids={kind:processes(EXECUTABLES[kind]) for kind in ('guard','filter','nav','lidar','map','agent')}
    assert all(len(ids[kind])==1 for kind in ('guard','filter','nav','lidar','map')),(ids)
    assert not processes('visual_navigation.py') and not processes('run_person_approach.py')
    backup=ROOT/'backups'/('before-rear-cable-forward-only-'+time.strftime('%Y%m%d-%H%M%S')+'.zip')
    with zipfile.ZipFile(backup,'x',zipfile.ZIP_DEFLATED) as z:
        for name in NAMES:z.write(ROOT/'tools'/name,'tools/'+name)
        z.writestr('before.json',json.dumps({'nav':before,'stationary':still,'processes':ids,'baseline':manifest['baseline']}))
    nav_status()
    for kind in ('nav','guard','filter'):
        stop(ids[kind][0],ROOT/'tools'/EXECUTABLES[kind])
    try:
        for name in NAMES:
            dest=ROOT/'tools'/name;temp=dest.with_suffix(dest.suffix+'.rear-cable-update')
            temp.write_bytes((HERE/'candidate'/name).read_bytes());temp.replace(dest)
        for name in NAMES:assert digest(ROOT/'tools'/name)==manifest['candidate'][name]
        protected={n:h for n,h in manifest['baseline'].items() if n not in NAMES}
        assert all(digest(ROOT/'tools'/n)==h for n,h in protected.items())
        for kind in ('guard','filter','nav'):start(kind)
    except Exception:
        for kind in ('nav','guard','filter'):
            for pid in processes(EXECUTABLES[kind]):stop(pid,ROOT/'tools'/EXECUTABLES[kind])
        with zipfile.ZipFile(backup) as z:
            for name in NAMES:(ROOT/'tools'/name).write_bytes(z.read('tools/'+name))
        for kind in ('guard','filter','nav'):start(kind)
        raise
    after=nav_status()
    assert after['policy_version']==9 and after['reverse_enabled'] is False and after['reverse_limit_m']==0.
    assert all(processes(EXECUTABLES[kind])==ids[kind] for kind in ('lidar','map','agent'))
    result={'applied':True,'revision':2,'rear_cable_end_m':.45,'policy_version':9,'reverse_enabled':False,'backup':str(backup),
            'files':{n:digest(ROOT/'tools'/n) for n in NAMES},'protected_files_unchanged':True,
            'lidar_map_agent_processes_preserved':True,'map_reset':False,'motion_requested':False,
            'old_goal_not_restarted':True,'before_stationary':still,'nav_after':after}
    (ROOT/'logs/rear-cable-forward-only-install-20261027-revision2.json').write_text(json.dumps(result,indent=2)+'\n')
    (ROOT/'tools/rear-cable-forward-only-installed-20261027.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k!='nav_after'}),flush=True)


if __name__=='__main__':main()
