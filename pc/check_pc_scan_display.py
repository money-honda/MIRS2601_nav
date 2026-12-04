import json,math,time
from pathlib import Path
import rclpy
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data

processes=[]
for p in Path('/proc').iterdir():
    if not p.name.isdigit():
        continue
    try:
        args=(p/'cmdline').read_bytes().split(b'\0')
        if any(b'rviz2' in a or b'ssh_republish.py' in a for a in args):
            env=dict(x.split('=',1) for x in (p/'environ').read_text().split('\0') if '=' in x)
            processes.append({'pid':int(p.name),'args':[a.decode(errors='replace') for a in args if a],
                              'ros_environment':{k:v for k,v in env.items() if k.startswith(('ROS_','RMW_','FASTRTPS_','FASTDDS_'))}})
    except OSError:
        pass
rclpy.init()
node=rclpy.create_node('inspect_pc_scan_display')
messages=[]
sub=node.create_subscription(LaserScan,'/scan',messages.append,qos_profile_sensor_data)
start=time.monotonic()
while time.monotonic()-start<15:
    rclpy.spin_once(node,timeout_sec=.1)
def endpoint(x):
    return {'name':x.node_name,'namespace':x.node_namespace,'reliability':str(x.qos_profile.reliability),'durability':str(x.qos_profile.durability)}
result={'processes':processes,'received':len(messages),'publishers':[endpoint(x) for x in node.get_publishers_info_by_topic('/scan')],
        'subscribers':[endpoint(x) for x in node.get_subscriptions_info_by_topic('/scan')]}
if messages:
    m=messages[-1]
    valid=[x for x in m.ranges if math.isfinite(x) and m.range_min<=x<=m.range_max]
    result['last_scan']={'frame':m.header.frame_id,'points':len(m.ranges),'valid_points':len(valid),'minimum_m':min(valid,default=None),
                         'maximum_m':max(valid,default=None),'stamp_age_s':time.time()-m.header.stamp.sec-m.header.stamp.nanosec/1e9}
print(json.dumps(result),flush=True)
node.destroy_node()
rclpy.shutdown()
