"""Record a USER-started straight trial; API stop only, no velocity publisher.

Only /cmd_vel_safe is subscribed. Never subscribe or publish raw /cmd_vel.
"""
import collections
import json
import math
import os
from pathlib import Path
import sys
import time
import urllib.request

HERE=Path(__file__).resolve().parent
ROOT=Path('/home/mirs2601/mirs260x_migration')
sys.path.insert(0,str(ROOT/'tools'))
import rclpy
from geometry_msgs.msg import Twist,PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64MultiArray,String

# 1 m at the user's new 0.10 m/s ceiling needs ~10 s plus startup time.
MAX_DRIVE_SECONDS=15.
MAX_WAIT_SECONDS=900.
# Moving steering is 0.9 * heading error up to the existing 0.25 rad
# in-place-turn threshold, so allow that normal correction (<=0.225 rad/s).
# Pure in-place turns remain disallowed for this straight-distance trial.
MAX_ANGULAR_RPS=.25


def clean(value):
    if isinstance(value,float):return value if math.isfinite(value) else None
    if isinstance(value,dict):return {k:clean(v) for k,v in value.items()}
    if isinstance(value,(tuple,list)):return [clean(v) for v in value]
    return value


def api(path,body=None):
    request=urllib.request.Request('http://127.0.0.1:8767/'+path,
        data=json.dumps(body).encode() if body is not None else None,
        headers={'Content-Type':'application/json'} if body is not None else {})
    with urllib.request.urlopen(request,timeout=.8) as response:return json.load(response)


def main():
    rclpy.init();node=rclpy.create_node('read_only_user_straight_calibration')
    assert node.context.get_domain_id()==90
    started=time.monotonic();stamp=time.strftime('%Y%m%d-%H%M%S')
    target=HERE/('straight-trial-'+stamp+'.jsonl')
    rows=collections.Counter();latest={};last={};scans={};nav=None
    first_motion=None;first_active=None;seen_active=False;inactive_since=None;stop_at=None
    report={'pid':os.getpid(),'log':str(target),'motion_started_by_agent':False,'operation':'record_and_stop_only',
            'max_drive_seconds':MAX_DRIVE_SECONDS,'max_angular_rps':MAX_ANGULAR_RPS,'requested_distance_m':1.}
    output=target.open('x')
    def write(kind,data):
        output.write(json.dumps(clean({'kind':kind,'at':time.time(),'monotonic':time.monotonic(),'data':data}),ensure_ascii=False,allow_nan=False)+'\n')
        output.flush();rows[kind]+=1
    def sample(kind,data):
        latest[kind]=data;last[kind]=time.monotonic();write(kind,data)
    def on_pose(msg):
        p=msg.pose.pose;q=p.orientation
        sample('pose',{'stamp':msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,'x':p.position.x,'y':p.position.y,
                       'a':math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))})
    def on_scan(kind,msg):
        scans[kind]={'stamp':[msg.header.stamp.sec,msg.header.stamp.nanosec],
            'frame_id':msg.header.frame_id,'ranges':list(msg.ranges),'angle_min':msg.angle_min,
            'angle_increment':msg.angle_increment,'range_min':msg.range_min,'range_max':msg.range_max}
    subscriptions=[node.create_subscription(Twist,'/cmd_vel_safe',lambda m:sample('safe',[m.linear.x,m.angular.z]),10),
        node.create_subscription(Float64MultiArray,'/rc_debug',lambda m:sample('diag',list(m.data)),10),
        node.create_subscription(PoseWithCovarianceStamped,'/pose',on_pose,10),
        node.create_subscription(String,'/front_stop/status',lambda m:sample('guard',json.loads(m.data)),10),
        node.create_subscription(LaserScan,'/scan_raw',lambda m:on_scan('raw',m),10),
        node.create_subscription(LaserScan,'/scan',lambda m:on_scan('filtered',m),10)]
    def stop(reason):
        nonlocal stop_at
        response=api('stop',{});stop_at=time.monotonic()
        item={'reason':reason,'at':time.time(),'response':response}
        report.setdefault('stop_requests',[]).append(item);write('stop_request',item)
        return stop_at
    ready=False;next_poll=0.;last_scan_write=0.
    try:
        while time.monotonic()-started<MAX_WAIT_SECONDS:
            rclpy.spin_once(node,timeout_sec=.02);now=time.monotonic()
            if now>=next_poll:
                nav=api('status');sample('navigation',nav);next_poll=now+.2
            if not ready:
                if now-started<3. or any(rows[k]<8 for k in ('safe','diag','pose','guard')):continue
                if nav.get('active') is not False or node.count_publishers('/cmd_vel')!=0:
                    raise RuntimeError('Must arm at rest without a motion publisher')
                if latest['safe']!=[0.,0.]:raise RuntimeError('Nonzero output before arming')
                if latest['guard']['latched'] or latest['guard']['scan_age_s']>.5:
                    raise RuntimeError('Fresh scans and an unlatched guard are required')
                ready=True;report['armed_at']=time.time();report['before']=nav
                write('scan_before',scans)
                (HERE/'ready.json').write_text(json.dumps(report,indent=2))
                print('READY',json.dumps(report),flush=True)
            if now-last_scan_write>.5:
                write('scan_snapshot',scans);last_scan_write=now
            active=nav.get('active') is True
            if active:
                if not seen_active:first_active=now;report['active_at']=time.time();write('active_start',nav)
                seen_active=True;inactive_since=None
                if nav.get('distance_mode')!='forward_distance' or nav.get('requested_distance_m')!=1.:
                    if stop_at is None:stop('unexpected_goal_mode_or_distance')
            elif seen_active and inactive_since is None:inactive_since=now
            v,w=latest['safe']
            if abs(v)+abs(w)>1e-6:
                if first_motion is None:first_motion=now;report['first_motion_at']=time.time()
                if (v<0. or abs(w)>MAX_ANGULAR_RPS or (abs(v)<1e-6 and abs(w)>1e-6)) and stop_at is None:
                    stop('nonstraight_or_reverse_command')
            if active and first_motion is not None and now-first_motion>=MAX_DRIVE_SECONDS and stop_at is None:stop('bounded_motion_time_limit')
            if active and first_active is not None and first_motion is None and now-first_active>4. and stop_at is None:stop('no_drive_output')
            if seen_active and (any(now-last.get(k,0.)>.5 for k in ('safe','diag','guard')) or latest['guard']['latched']) and stop_at is None:
                stop('monitor_or_guard_not_fresh')
            if stop_at is not None and now-stop_at>.5 and (active or abs(v)+abs(w)>1e-6):stop('stop_retry')
            if seen_active and not active and inactive_since is not None and now-inactive_since>=4.:
                if latest['safe']!=[0.,0.] or node.count_publishers('/cmd_vel')!=0:raise RuntimeError('Final zero output not confirmed')
                attempt={'state':nav['state'],'after':nav,'at':time.time(),'finished_zero':True}
                report.setdefault('attempts',[]).append(attempt);write('scan_after',scans);write('attempt_finished',attempt)
                if nav['state']=='arrived':
                    report.update(finished_zero=True,after=nav,elapsed_s=now-started);break
                # Keep evidence and the stop-only safeguard if the operator
                # retries after an error. Never silently leave a retry unrecorded.
                (HERE/'attempts.json').write_text(json.dumps(clean(report),ensure_ascii=False,indent=2)+'\n')
                seen_active=False;first_active=None;first_motion=None;inactive_since=None;stop_at=None
        else:
            stop('waiting_expired');report['expired']=True
    except Exception as error:
        report['error']=str(error)
        if ready:
            try:stop('recording_error')
            except Exception as stop_error:report['stop_error']=str(stop_error)
        raise
    finally:
        report['counts']=dict(rows);report['elapsed_s']=time.monotonic()-started
        (HERE/'result.json').write_text(json.dumps(clean(report),ensure_ascii=False,indent=2)+'\n')
        output.close();node.destroy_node();rclpy.shutdown()
        print('RESULT',json.dumps(clean(report),ensure_ascii=False),flush=True)


if __name__=='__main__':main()
