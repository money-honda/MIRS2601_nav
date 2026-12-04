"""Explicitly armed, bounded forward check. Never start without physical readiness."""
import argparse,json,math,time
from pathlib import Path
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32MultiArray,Float64MultiArray,String

def main():
    a=argparse.ArgumentParser();a.add_argument('--armed',action='store_true');args=a.parse_args()
    if not args.armed:raise SystemExit('Requires explicit --armed after physical safety confirmation')
    rclpy.init();n=rclpy.create_node('forward_1m_check')
    guard=[];enc=[];diag=[];vel=[];pub=None;sent=False;result={'status':'preflight'};trace_start=time.monotonic();drive_begin=None;stationary_range=None
    scale=2*math.pi*.04/4096
    def ec(m):
        if len(m.data)>=2:enc.append((time.monotonic(),list(m.data[:2])))
    def dc(m):
        if len(m.data)>=12:diag.append((time.monotonic(),list(m.data)))
    def guard_callback(m):
        row=(time.monotonic(),json.loads(m.data))
        changed=not guard or guard[-1][1]['reason']!=row[1]['reason']
        guard.append(row)
        if changed and drive_begin is not None:
            print(json.dumps({'event':'guard_change','elapsed_drive_s':row[0]-drive_begin,'state':row[1]}),flush=True)
    n.create_subscription(String,'/front_stop/status',guard_callback,10)
    n.create_subscription(Int32MultiArray,'/encoder',ec,10)
    n.create_subscription(Float64MultiArray,'/rc_debug',dc,10)
    n.create_subscription(Float64MultiArray,'/vel',lambda m:vel.append((time.monotonic(),list(m.data))),10)
    try:
        start=time.monotonic()
        while time.monotonic()-start<10:rclpy.spin_once(n,timeout_sec=.05)
        now=time.monotonic()
        if not guard or now-guard[-1][0]>.3 or guard[-1][1]['latched'] or guard[-1][1]['scan_reason']!='clear':raise RuntimeError('Front stop not ready or obstacle detected')
        if len(enc)<10 or not diag or now-enc[-1][0]>.5 or now-diag[-1][0]>.5:raise RuntimeError('Missing fresh encoder/diagnostic data')
        if n.count_publishers('/cmd_vel')!=0:raise RuntimeError('Another cmd_vel publisher exists')
        if diag[-1][1][5]!=1 or any(diag[-1][1][i]!=0 for i in (3,4,6,7,8,9)):raise RuntimeError('Controller not idle in ROS mode')
        stationary = [x for x in enc if now - x[0] <= 3.0]
        if len(stationary) < 10 or stationary[-1][0] - stationary[0][0] < 2.0:raise RuntimeError('Missing recent stationary window')
        stationary_range = [max(x[1][i] for x in stationary)-min(x[1][i] for x in stationary) for i in (0,1)]
        if any(x > 50 for x in stationary_range):raise RuntimeError('Stationary encoder range too large')
        pub=n.create_publisher(Twist,'/cmd_vel',10)
        deadline=time.monotonic()+3
        while pub.get_subscription_count()<1 and time.monotonic()<deadline:rclpy.spin_once(n,timeout_sec=.05)
        if pub.get_subscription_count()!=1 or n.count_publishers('/cmd_vel')!=1:raise RuntimeError('Unexpected command endpoints')
        if time.monotonic()-enc[-1][0]>.5:raise RuntimeError('Encoder stale before drive')
        base=enc[-1][1];begin=time.monotonic();drive_begin=begin;v=Twist();v.linear.x=.10
        reason='time_limit';previous=enc[-1]
        while time.monotonic()-begin<45:
            rclpy.spin_once(n,timeout_sec=.02);now=time.monotonic()
            if now-enc[-1][0]>.5 or now-diag[-1][0]>.5:reason='feedback_timeout';break
            if n.count_publishers('/cmd_vel')!=1:reason='unexpected_publisher';break
            latest=enc[-1];distance=[(latest[1][i]-base[i])*scale for i in (0,1)]
            if min(distance)<-.006:reason='reverse_counts';break
            if abs(distance[0]-distance[1])>.03:reason='left_right_difference';break
            if latest[0]!=previous[0] and max(abs(latest[1][i]-previous[1][i]) for i in (0,1))>1000:reason='count_jump';break
            previous=latest
            if max(distance)>1.05:reason='distance_limit';break
            if sum(distance)/2>=1.0:reason='target_reached';break
            if not guard or now-guard[-1][0]>.5:reason='guard_feedback_timeout';break
            if guard[-1][1]['latched']:reason='guard_fault_latched';break
            waiting=guard[-1][1]['reason'] in ('front_obstacle','confirming_clear')
            if now-begin>2 and min(distance)<.005 and not waiting:reason='no_progress';break
            pub.publish(v);sent=True
        result={'status':reason,'duration_s':time.monotonic()-begin,'baseline':base,'last_counts':enc[-1][1],'distance_m':[(enc[-1][1][i]-base[i])*scale for i in (0,1)]}
    except Exception as e:result={'status':'aborted','reason':str(e)}
    finally:
        if pub is not None and sent:
            stop=Twist();until=time.monotonic()+1
            while time.monotonic()<until:
                pub.publish(stop);rclpy.spin_once(n,timeout_sec=.05)
            until=time.monotonic()+1.5
            while time.monotonic()<until:rclpy.spin_once(n,timeout_sec=.05)
            result['diag_after_stop']=diag[-1][1] if diag else None
        result['guard_trace']=[[round(t-trace_start,4),x] for t,x in guard]
        result['motion_command_sent']=sent
        result['requested_speed_m_s']=.10
        result['preflight_stationary_range']=stationary_range
        result['preflight_stationary_window_s']=3.0
        result['target_distance_m']=1.0
        result['test_type']='obstacle_stop_and_resume'
        result['total_time_limit_s']=45
        result['distance_scale_m_per_count']=scale
        result['drive_begin_relative_s']=drive_begin-trace_start if drive_begin is not None else None
        result['encoder_trace']=[[round(t-trace_start,4),x] for t,x in enc]
        result['diagnostic_trace']=[[round(t-trace_start,4),x] for t,x in diag]
        result['velocity_trace']=[[round(t-trace_start,4),x] for t,x in vel]
        log=Path('logs')/('forward-1m-result-'+time.strftime('%Y%m%d-%H%M%S')+'.json')
        log.write_text(json.dumps(result,indent=2))
        result.pop('guard_trace',None);result.pop('encoder_trace',None);result.pop('diagnostic_trace',None);result.pop('velocity_trace',None);result['log']=str(log)
        print(json.dumps(result),flush=True)
        n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
