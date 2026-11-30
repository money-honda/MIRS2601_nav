"""Read-only hardware preview snapshot. Never creates a velocity publisher."""
import json, math, time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Float64MultiArray
rclpy.init(); node=Node('lidar_follow_preview_observer')
scans=[]; safe=[]; diag=[]; statuses=[]
node.create_subscription(LaserScan,'/scan',lambda m:scans.append({'points':len(m.ranges),'valid':sum(math.isfinite(v) and m.range_min<=v<=m.range_max for v in m.ranges)}),qos_profile_sensor_data)
node.create_subscription(Twist,'/cmd_vel_safe',lambda m:safe.append([m.linear.x,m.angular.z]),10)
node.create_subscription(Float64MultiArray,'/rc_debug',lambda m:diag.append(list(m.data)),10)
node.create_subscription(String,'/lidar_follow/status',lambda m:statuses.append(json.loads(m.data)),10)
try:
    deadline=time.monotonic()+8
    while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
    result={'scan_samples':len(scans),'last_scan':scans[-1] if scans else None,'safe_samples':len(safe),
            'safe_all_zero':all(all(abs(v)<1e-6 for v in row) for row in safe),
            'diag_samples':len(diag),'raw_cmd_publishers':node.count_publishers('/cmd_vel'),
            'camera_target_publishers':node.count_publishers('/person_target'),
            'follow_status':statuses[-1] if statuses else None}
    print(json.dumps(result,ensure_ascii=False))
    Path('/home/mirs2601/mirs260x_migration/logs/lidar-follow-preview-20261018.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
finally:
    node.destroy_node();rclpy.shutdown()