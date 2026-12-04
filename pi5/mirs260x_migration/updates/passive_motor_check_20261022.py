"""Read-only stationary telemetry capture. Publishes no commands."""
import json,time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Int32MultiArray,Float64MultiArray
from geometry_msgs.msg import Twist
rclpy.init()
n=rclpy.create_node('passive_stationary_motor_check')
events=[]
def receive(topic,msg):
    events.append({'at':time.monotonic(),'topic':topic,'value':list(msg.data) if hasattr(msg,'data') else [msg.linear.x,msg.angular.z]})
subscriptions=[]
for topic,kind,qos in [('/encoder',Int32MultiArray,qos_profile_sensor_data),('/rc_debug',Float64MultiArray,10),('/vel',Float64MultiArray,10),('/cmd_vel_safe',Twist,10)]:
    subscriptions.append(n.create_subscription(kind,topic,lambda msg,t=topic:receive(t,msg),qos))
end=time.monotonic()+18
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
summary={}
for topic in ('/encoder','/rc_debug','/vel','/cmd_vel_safe'):
    values=[e['value'] for e in events if e['topic']==topic]
    summary[topic]={'samples':len(values),'publishers':[{'name':p.node_name,'namespace':p.node_namespace} for p in n.get_publishers_info_by_topic(topic)]}
    if values:
        summary[topic].update(first=values[0],last=values[-1],minimum=[min(v[i] for v in values) for i in range(len(values[0]))],maximum=[max(v[i] for v in values) for i in range(len(values[0]))])
out={'summary':summary,'events':events,'raw_cmd_publishers':[p.node_name for p in n.get_publishers_info_by_topic('/cmd_vel')]}
Path('logs/passive-motor-check-20261022.json').write_text(json.dumps(out,ensure_ascii=False,indent=2))
print(json.dumps({k:v for k,v in out.items() if k!='events'},ensure_ascii=False),flush=True)
n.destroy_node();rclpy.shutdown()
