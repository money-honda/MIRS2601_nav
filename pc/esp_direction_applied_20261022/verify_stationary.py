"""Read-only telemetry check after the left motor polarity firmware update."""
import json,time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32MultiArray,Float64MultiArray
rclpy.init();node=rclpy.create_node('left_direction_stationary_verification')
enc=[];diag=[];safe=[]
node.create_subscription(Int32MultiArray,'/encoder',lambda m:enc.append(list(m.data)),qos_profile_sensor_data)
node.create_subscription(Float64MultiArray,'/rc_debug',lambda m:diag.append(list(m.data)),qos_profile_sensor_data)
node.create_subscription(Twist,'/cmd_vel_safe',lambda m:safe.append([m.linear.x,m.angular.z]),10)
try:
 until=time.monotonic()+15
 while time.monotonic()<until:
  rclpy.spin_once(node,timeout_sec=.025)
  if len(enc)>=30 and len(diag)>=30 and len(safe)>=30:break
 result={'encoder_samples':len(enc),'diagnostic_samples':len(diag),'safe_samples':len(safe),
  'raw_cmd_publishers':node.count_publishers('/cmd_vel'),
  'nonzero_diagnostic_outputs':sum(any(abs(d[i])>1e-6 for i in (3,4,6,7,8,9)) for d in diag),
  'nonzero_safe_outputs':sum(any(abs(v)>1e-6 for v in q) for q in safe),
  'both_pwm_attached':bool(diag) and all(d[10:12]==[1.,1.] for d in diag),
  'encoder_first':enc[0] if enc else None,'encoder_last':enc[-1] if enc else None,
  'encoder_range':[max(v[i] for v in enc)-min(v[i] for v in enc) for i in (0,1)] if enc else None,
  'last_diagnostic':diag[-1] if diag else None}
 result['passed']=(len(enc)>=30 and len(diag)>=30 and len(safe)>=30 and result['raw_cmd_publishers']==0
  and result['nonzero_diagnostic_outputs']==0 and result['nonzero_safe_outputs']==0 and result['both_pwm_attached'])
 path=Path(__file__).resolve().parents[1]/'logs/left-direction-stationary-20261022.json'
 path.write_text(json.dumps(result,indent=2));print(json.dumps(result))
finally:node.destroy_node();rclpy.shutdown()
