"""Read-only hand-push encoder recorder. No publisher or drive/reset service."""
import collections
import json
from pathlib import Path
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Int32MultiArray,Float64MultiArray
from geometry_msgs.msg import Twist

ROOT=Path('/home/mirs2601/mirs260x_migration/logs')


def main():
    rclpy.init()
    node=rclpy.create_node('encoder_handpush_recorder')
    stamp=time.strftime('%Y%m%d-%H%M%S')
    trace_path=ROOT/('encoder-handpush-'+stamp+'.jsonl')
    stop_path=trace_path.with_suffix('.stop')
    reset_path=trace_path.with_suffix('.baseline')
    summary_path=trace_path.with_suffix('.json')
    current_path=ROOT/'encoder-handpush-current.json'
    encoder=diagnostic=None
    encoder_at=diagnostic_at=safe_at=None
    baseline=None
    ready=False
    error=None
    counts=collections.Counter()
    recent=collections.deque(maxlen=100)
    started=time.monotonic()
    trace=trace_path.open('x')
    def event(kind,data):
        trace.write(json.dumps({'at':time.time(),'elapsed_s':time.monotonic()-started,'kind':kind,'data':data})+'\n')
        trace.flush()
    def on_encoder(message):
        nonlocal encoder,encoder_at
        if len(message.data)<2:return
        encoder=list(message.data[:2]);encoder_at=time.monotonic()
        counts['encoder']+=1;recent.append((encoder_at,encoder));event('encoder',encoder)
    def on_diagnostic(message):
        nonlocal diagnostic,diagnostic_at,error
        diagnostic=list(message.data);diagnostic_at=time.monotonic();counts['diagnostic']+=1
        event('diagnostic',diagnostic)
        if len(diagnostic)>=12 and any(abs(diagnostic[i])>1e-6 for i in (3,4,6,7,8,9)):
            error='unexpected_motor_output';event('invalid',error)
    def on_safe(message):
        nonlocal safe_at,error
        safe_at=time.monotonic();counts['safe']+=1
        values=[message.linear.x,message.angular.z];event('safe',values)
        if any(abs(v)>1e-9 for v in values):error='unexpected_safe_velocity';event('invalid',error)
    subscriptions=[node.create_subscription(Int32MultiArray,'/encoder',on_encoder,qos_profile_sensor_data),
        node.create_subscription(Float64MultiArray,'/rc_debug',on_diagnostic,qos_profile_sensor_data),
        node.create_subscription(Twist,'/cmd_vel_safe',on_safe,10)]
    last_save=0.
    try:
        while time.monotonic()-started<600 and not stop_path.exists() and error is None:
            rclpy.spin_once(node,timeout_sec=.05)
            now=time.monotonic()
            fresh=all(t is not None and now-t<1. for t in (encoder_at,diagnostic_at,safe_at))
            if node.count_publishers('/cmd_vel'):
                error='unexpected_command_publisher';event('invalid',error)
            if fresh and not ready and now-started>=3.:
                baseline=encoder[:];ready=True;event('baseline',baseline)
                print(json.dumps({'ready':True,'baseline':baseline,'trace':str(trace_path),'summary':str(summary_path)}),flush=True)
            if ready and reset_path.exists() and fresh:
                reset_path.unlink();baseline=encoder[:];recent.clear();event('baseline_reset',baseline)
            if now-last_save>=1.:
                rows=[v for at,v in recent if now-at<=3.]
                summary={'ready':ready and fresh and error is None,'recording':error is None,
                    'baseline':baseline,'last_counts':encoder,
                    'delta':[encoder[i]-baseline[i] for i in (0,1)] if baseline and encoder else None,
                    'recent_3s_range':[max(v[i] for v in rows)-min(v[i] for v in rows) for i in (0,1)] if rows else None,
                    'counts':dict(counts),'last_diagnostic':diagnostic,
                    'encoder_age_s':None if encoder_at is None else now-encoder_at,'error':error,
                    'elapsed_s':now-started,'trace':str(trace_path),'summary':str(summary_path),
                    'stop_marker':str(stop_path),'baseline_marker':str(reset_path),'motion_requested':False}
                for path in (summary_path,current_path):
                    tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(summary,indent=2));tmp.replace(path)
                last_save=now
        summary['recording']=False;summary['ready']=False
        summary['finish_reason']=error or ('requested_stop' if stop_path.exists() else 'ten_minute_limit')
        summary['error']=error
        for path in (summary_path,current_path):path.write_text(json.dumps(summary,indent=2))
        print(json.dumps({'finished':True,'reason':summary['finish_reason'],'summary':str(summary_path)}),flush=True)
    finally:
        trace.close();node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
