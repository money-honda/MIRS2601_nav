import json
import time
from pathlib import Path
import rclpy
from std_msgs.msg import Int32MultiArray, Float64MultiArray
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data

rclpy.init()
node = rclpy.create_node('handpush_resume_observer')
start = time.monotonic()
root = Path('/home/mirs2601/mirs260x_migration/logs')
trace_path = root / ('handpush-resume-20261012-' + time.strftime('%H%M%S') + '.jsonl')
summary_path = root / 'handpush-resume-20261012-current.json'
stop_path = trace_path.with_suffix('.stop')
encoder_rows, diagnostic_rows = [], []
scan_count = 0
last_scan = None
last_odom = None
baseline = None
with trace_path.open('w') as trace:
    def record(kind, data):
        row = [time.monotonic()-start, data]
        trace.write(json.dumps({'kind':kind,'elapsed_s':row[0],'data':data})+'\n')
        trace.flush()
        return row

    def encoder(message):
        encoder_rows.append(record('encoder',list(message.data)))

    def diagnostic(message):
        diagnostic_rows.append(record('diagnostic',list(message.data)))

    def scan(message):
        global scan_count, last_scan
        scan_count += 1
        last_scan = time.monotonic()-start

    def odom(message):
        global last_odom
        p, q = message.pose.pose.position, message.pose.pose.orientation
        last_odom = {'x':p.x,'y':p.y,'qz':q.z,'qw':q.w}
        record('odom', last_odom)

    subscriptions = [
        node.create_subscription(Int32MultiArray,'/encoder',encoder,10),
        node.create_subscription(Float64MultiArray,'/rc_debug',diagnostic,10),
        node.create_subscription(LaserScan,'/scan',scan,qos_profile_sensor_data),
        node.create_subscription(Odometry,'/odom',odom,10),
    ]
    last_save = start
    ready = False
    while time.monotonic()-start < 600 and not stop_path.exists():
        rclpy.spin_once(node,timeout_sec=0.1)
        now = time.monotonic()
        if not ready and now-start >= 5:
            if not encoder_rows or not diagnostic_rows:
                print('No encoder or diagnostic input; recording not ready',flush=True)
                break
            if node.count_publishers('/cmd_vel') or any(diagnostic_rows[-1][1][i] != 0 for i in (3,4,6,7,8,9)):
                print('Unexpected command source or motor output; recording not ready',flush=True)
                break
            baseline = encoder_rows[-1][1]
            ready = True
            print(json.dumps({'ready':True,'baseline':baseline,'odom':last_odom,'trace':str(trace_path)}),flush=True)
        if now-last_save >= 1:
            recent = [row[1] for row in encoder_rows if row[0] > now-start-3]
            summary = {
                'elapsed_s':now-start,'baseline':baseline,
                'last_counts':encoder_rows[-1][1] if encoder_rows else None,
                'delta':[encoder_rows[-1][1][i]-baseline[i] for i in (0,1)] if baseline is not None else None,
                'recent_range':[max(row[i] for row in recent)-min(row[i] for row in recent) for i in (0,1)] if recent else None,
                'last_diagnostic':diagnostic_rows[-1][1] if diagnostic_rows else None,
                'cmd_vel_publishers':node.count_publishers('/cmd_vel'),
                'scan_count':scan_count,
                'since_last_scan_s':now-start-last_scan if last_scan is not None else None,
                'odom':last_odom,'trace':str(trace_path),'stop_marker':str(stop_path),'ready':ready,
            }
            temporary = summary_path.with_suffix('.tmp')
            temporary.write_text(json.dumps(summary,indent=2))
            temporary.replace(summary_path)
            last_save = now
    print(json.dumps({'recording_finished':True,'trace':str(trace_path)}),flush=True)
node.destroy_node()
rclpy.shutdown()

