"""At rest only: briefly remove the map-image subscriber, then always restore it."""
import datetime,json,os,signal,subprocess,sys,time
from pathlib import Path
ROOT=Path('/home/mirs2601/mirs260x_migration')
sys.path.insert(0,str(ROOT/'tools'))
from reload_motion import wait_zero_output
wait_zero_output()
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped,Twist
rclpy.init();node=rclpy.create_node('camera_map_latency_audit')
assert node.context.get_domain_id()==90
phase='before';poses={};safe=[];phases={};restored=None
def pose(message):
    age=(node.get_clock().now().nanoseconds-message.header.stamp.sec*10**9-message.header.stamp.nanosec)*1e-9
    poses.setdefault(phase,[]).append(age)
subs=[node.create_subscription(PoseWithCovarianceStamped,'/pose',pose,10),
      node.create_subscription(Twist,'/cmd_vel_safe',lambda m:safe.append((m.linear.x,m.angular.z)),10)]
def observe(label,seconds):
    global phase
    phase=label;end=time.monotonic()+seconds
    while time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=.05)
        if node.count_publishers('/cmd_vel')!=0:raise RuntimeError('Navigation started; ending audit')
        if any(abs(v)+abs(w)>1e-9 for v,w in safe):raise RuntimeError('Nonzero output; ending audit')
    ages=poses.get(label,[])
    phases[label]={'pose_count':len(ages),'pose_ages_s':ages,'map_subscribers':node.count_subscribers('/map')}
    print(label,json.dumps(phases[label]),flush=True)
original=[]
for proc in Path('/proc').iterdir():
    if not proc.name.isdigit():continue
    try:
        argv=[x.decode() for x in (proc/'cmdline').read_bytes().split(b'\0') if x]
        if len(argv)>1 and argv[1]==str(ROOT/'tools/dynamic_map.py') and proc.stat().st_uid==os.getuid():original.append(int(proc.name))
    except OSError:pass
assert len(original)==1,original
pid=original[0];stopped=False
try:
    observe('before',8)
    names=[i.node_name for i in node.get_subscriptions_info_by_topic('/map')]
    assert names==['dynamic_map'],names
    os.kill(pid,signal.SIGINT);stopped=True
    end=time.monotonic()+8
    while (Path('/proc')/str(pid)).exists() and time.monotonic()<end:time.sleep(.1)
    if (Path('/proc')/str(pid)).exists():raise RuntimeError('Map image node has not stopped')
    observe('without_map_raster_subscriber',12)
finally:
    if stopped and not (Path('/proc')/str(pid)).exists():
        stamp=datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
        log=ROOT/'logs'/('dynamic-map-restored-'+stamp+'.log')
        with log.open('xb') as output:
            restored=subprocess.Popen(['python3',str(ROOT/'tools/dynamic_map.py')],cwd=ROOT,
                                      stdin=subprocess.DEVNULL,stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
        observe('restored',10)
        if restored.poll() is not None:raise RuntimeError('Restoring map display failed; see '+str(log))
    result={'phases':phases,'restored_dynamic_map_pid':restored.pid if restored else pid,
            'safe_nonzero':sum(abs(v)+abs(w)>1e-9 for v,w in safe),'motion_started':False}
    (ROOT/'updates/camera-approach-resume-20261031/map-raster-audit.json').write_text(json.dumps(result,indent=2))
    node.destroy_node();rclpy.shutdown()
print(json.dumps(result,indent=2))
