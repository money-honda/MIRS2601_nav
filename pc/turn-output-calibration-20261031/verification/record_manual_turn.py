"""Read-only user-operated calibration evidence. No velocity publisher/service."""
import json,math,os,time
from pathlib import Path
import rclpy
from geometry_msgs.msg import Twist,PoseWithCovarianceStamped
from std_msgs.msg import Float64MultiArray,String

HERE=Path(__file__).resolve().parent
stamp=time.strftime('%Y%m%d-%H%M%S');target=HERE/('manual-turn-'+stamp+'.jsonl')
stop=HERE/'stop-recording';ready=HERE/'recorder-ready.json'
assert not stop.exists(),'Remove the previous explicit stop marker before a new recording'
rclpy.init();node=rclpy.create_node('read_only_manual_turn_calibration')
assert node.context.get_domain_id()==90
counts={};begin=time.monotonic();records=[]
def save(kind,data):
    item={'at':time.time(),'monotonic':time.monotonic(),'kind':kind,'data':data}
    records.append(item);counts[kind]=counts.get(kind,0)+1
    out.write(json.dumps(item,ensure_ascii=False,allow_nan=False)+'\n');out.flush()
def diag(m):
    save('diag',[float(v) if math.isfinite(v) else None for v in m.data])
def pose(m):
    p=m.pose.pose;q=p.orientation
    save('pose',{'stamp':m.header.stamp.sec+m.header.stamp.nanosec*1e-9,'x':p.position.x,'y':p.position.y,
                 'a':math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))})
with target.open('x') as out:
    subs=[node.create_subscription(Twist,'/cmd_vel_safe',lambda m:save('safe',[m.linear.x,m.angular.z]),10),
          node.create_subscription(Float64MultiArray,'/rc_debug',diag,10),
          node.create_subscription(PoseWithCovarianceStamped,'/pose',pose,10),
          node.create_subscription(String,'/front_stop/status',lambda m:save('guard',json.loads(m.data)),10)]
    initialized=False
    try:
        while time.monotonic()-begin<600 and not stop.exists():
            rclpy.spin_once(node,timeout_sec=.05)
            if not initialized and all(counts.get(k,0)>=5 for k in ('safe','diag','guard','pose')):
                state={'ready':True,'path':str(target),'pid':os.getpid(),'started_at':time.time(),'publishes_motion':False}
                ready.write_text(json.dumps(state,indent=2));initialized=True;print('RECORDING_READY',json.dumps(state),flush=True)
        if not initialized:raise RuntimeError('No complete fresh diagnostics received')
    finally:
        node.destroy_node();rclpy.shutdown()
summary={'path':str(target),'counts':counts,'elapsed_s':time.monotonic()-begin,'motion_command_sent':False}
target.with_suffix('.summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary),flush=True)
