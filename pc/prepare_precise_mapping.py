import json
import math
import time
from pathlib import Path
import yaml
import rclpy
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32MultiArray

rclpy.init()
node=rclpy.create_node('prepare_precise_mapping')
odom=[]
encoder=[]
subs=[node.create_subscription(Odometry,'/odom',lambda m:odom.append(m),10),node.create_subscription(Int32MultiArray,'/encoder',lambda m:encoder.append(list(m.data)),10)]
start=time.monotonic()
while time.monotonic()-start<10:rclpy.spin_once(node,timeout_sec=0.1)
if not odom or not encoder:raise RuntimeError('No current odom or encoder input')
recent=encoder[-40:]
ranges=[max(row[i] for row in recent)-min(row[i] for row in recent) for i in (0,1)]
if any(value>20 for value in ranges):raise RuntimeError('Current encoder counts are still changing; do not reload graph yet')
if node.count_publishers('/cmd_vel'):raise RuntimeError('Unexpected command publisher')
pose=odom[-1].pose.pose
initial_pose=[pose.position.x,pose.position.y,2*math.atan2(pose.orientation.z,pose.orientation.w)]
root=Path('/home/mirs2601/mirs260x_migration')
settings=yaml.safe_load((root/'tools/mobile-mapping/params.yaml').read_text())
parameters=settings['slam_toolbox']['ros__parameters']
parameters['check_min_dist_and_heading_precisely']=True
parameters['map_file_name']=str(root/'maps/mobile-20261011/before_precise_gate')
parameters['map_start_pose']=initial_pose
parameters['map_start_at_dock']=False
output=root/'maps/mobile-20261011/precise-recovery-params.yaml'
output.write_text(yaml.safe_dump(settings,sort_keys=False))
print(json.dumps({'current_pose':initial_pose,'encoder_last':encoder[-1],'recent_encoder_range':ranges,'params':str(output)}),flush=True)
node.destroy_node()
rclpy.shutdown()
