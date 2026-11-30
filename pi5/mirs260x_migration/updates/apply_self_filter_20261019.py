"""Pi-only staged update, with saved map, checked processes and motor power OFF."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time


ROOT=Path('/home/mirs2601/mirs260x_migration')
STAGE=ROOT/'updates/self-filter-test-20261019'


def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def process_info():
    result={}
    for path in Path('/proc').iterdir():
        if not path.name.isdigit():continue
        try:
            args=(path/'cmdline').read_bytes().split(b'\0')
            if not args or not args[0]:continue
            if b'ROS_DOMAIN_ID=90' not in (path/'environ').read_bytes().split(b'\0'):continue
            result[int(path.name)]={'args':[os.fsdecode(v) for v in args if v],
                                    'group':os.getpgid(int(path.name))}
        except (OSError,ValueError):pass
    return result


def alive(pid):
    try:return Path(f'/proc/{pid}/stat').read_text().split(') ')[1].split()[0]!='Z'
    except FileNotFoundError:return False


def stationary_check():
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    from geometry_msgs.msg import Twist
    rclpy.init();n=Node('self_filter_update_stationary_check');rows=[];safe=[]
    n.create_subscription(String,'/lidar_follow/status',lambda m:rows.append(json.loads(m.data)),10)
    n.create_subscription(Twist,'/cmd_vel_safe',lambda m:safe.append((m.linear.x,m.angular.z)),10)
    try:
        end=time.monotonic()+3
        while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
        assert n.count_publishers('/cmd_vel')==0,'Active command publisher exists'
        assert safe and all(abs(v)+abs(w)<1e-6 for v,w in safe),'Nonzero or missing safe output'
        assert rows and not rows[-1]['armed'] and not rows[-1]['motion_enabled'],'Following is not stopped'
        return {'safe_samples':len(safe),'raw_cmd_publishers':0,'armed':False,'motion_enabled':False}
    finally:n.destroy_node();rclpy.shutdown()


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--motor-power-disconnected',action='store_true');a=parser.parse_args()
    assert a.motor_power_disconnected,'Disconnect motor battery before this update'
    assert os.environ.get('ROS_DOMAIN_ID')=='90'
    assert not os.environ.get('MIRS_SELF_FILTER_CONFIG'),'Do not inherit a test profile'
    verification=json.loads((STAGE/'verification.json').read_text());assert verification['passed']
    m=json.loads((STAGE/'self-filter-manifest.json').read_text())
    for name,h in m['sha256'].items():assert digest(STAGE/name)==h,name
    for name,h in m['required_previous_hashes'].items():assert digest(ROOT/'tools'/name)==h,name
    assert digest(ROOT/'tools/mirs_command.py')==m['required_previous_mirs_command_sha256']
    for name in ('self_filter_model.py','scan_self_filter.py','self_filter_config.json'):
        assert not (ROOT/'tools'/name).exists(),'Unexpected existing self-filter: '+name
    saved=(ROOT/'logs/self-filter-saved-map-20261019.txt').read_text().strip()
    assert saved.startswith(str(ROOT/'maps')+'/')
    assert all(Path(saved+ext).is_file() for ext in ('.pgm','.yaml','.posegraph','.data'))
    stationary=stationary_check();info=process_info()
    map_nodes=[p for p,d in info.items() if Path(d['args'][0]).name=='async_slam_toolbox_node']
    lidar_nodes=[p for p,d in info.items() if Path(d['args'][0]).name=='sllidar_node']
    assert len(map_nodes)==len(lidar_nodes)==1,(map_nodes,lidar_nodes)
    groups={info[p]['group'] for p in map_nodes+lidar_nodes}
    assert len(groups)==2 and os.getpgrp() not in groups
    for pid,token in ((map_nodes[0],'mapping-y-forward.launch.py'),(lidar_nodes[0],'sllidar_ros2')):
        group=info[pid]['group'];assert group in info
        assert any(token in v for v in info[group]['args']),(group,info[group])
    scripts={'front_obstacle_stop.py','pin_navigation.py','run_person_approach.py'}
    singles=[p for p,d in info.items() if any(Path(arg).name in scripts for arg in d['args'][1:4])]
    group_members=[p for p,d in info.items() if d['group'] in groups]
    backup=ROOT/'backups'/('self-filter-'+time.strftime('%Y%m%d-%H%M%S'));backup.mkdir(parents=True)
    for name in m['install_files']+['SELF_FILTER.md','person_approach/lidar-follow-installed-manifest.json']:
        source=ROOT/'tools'/name
        if source.is_file():
            dest=backup/'tools'/name;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(source,dest)
    (backup/'before.json').write_text(json.dumps({'stationary':stationary,'saved_map':saved,
        'stopped_scripts':{p:info[p] for p in singles},'stopped_groups':{g:info[g] for g in groups}},indent=2))
    print('BACKUP',backup,'MAP',saved,flush=True)
    for pid in singles:os.kill(pid,signal.SIGINT)
    for group in groups:os.killpg(group,signal.SIGINT)
    deadline=time.monotonic()+10
    while time.monotonic()<deadline and any(alive(p) for p in singles+group_members):time.sleep(.1)
    assert not any(alive(p) for p in singles+group_members),'Old process did not stop; sources not replaced'
    for name in m['install_files']+['SELF_FILTER.md']:
        target=ROOT/'tools'/name;shutil.copy2(STAGE/name,target);assert digest(target)==m['sha256'][name]
    for name,h in m['sha256'].items():
        if name.startswith('person_approach/'):assert digest(ROOT/'tools'/name)==h,name
    (ROOT/'tools/self-filter-installed-manifest.json').write_text(json.dumps(m,indent=2))
    (ROOT/'tools/person_approach/lidar-follow-installed-manifest.json').write_text(json.dumps(m,indent=2))
    log=ROOT/'logs/self-filter-startup-20261019.log'
    with log.open('wb') as output:r=subprocess.run(['bash','tools/mirs-command.sh','up'],cwd=ROOT,stdout=output,stderr=subprocess.STDOUT,timeout=65)
    print(log.read_text()[-2200:],flush=True);assert r.returncode==0,'Inspect startup log; motor battery must stay disconnected'
    with (ROOT/'logs/lidar-follow-preview-self-filter-20261019.log').open('ab') as output:
        p=subprocess.Popen(['/usr/bin/python3','-u','tools/person_approach/run_person_approach.py','lidar-node'],cwd=ROOT,
            stdin=subprocess.DEVNULL,stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
    result={'version':m['version'],'backup':str(backup),'saved_map':saved,'preview_pid':p.pid,
            'motion_enabled':False,'arm_called':False,'installed_files':m['install_files']}
    (ROOT/'logs/self-filter-install-20261019.json').write_text(json.dumps(result,indent=2))
    print('SELF_FILTER_INSTALLED',json.dumps(result),flush=True)


if __name__=='__main__':main()
