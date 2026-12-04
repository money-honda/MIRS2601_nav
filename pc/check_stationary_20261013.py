import json
import time
import rclpy
from std_msgs.msg import Int32MultiArray, Float64MultiArray
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data

rclpy.init()
node = rclpy.create_node('resume_stationary_observer')
start = time.monotonic()
encoders, diagnostics, scans = [], [], []
subscriptions = [
    node.create_subscription(Int32MultiArray, '/encoder', lambda m: encoders.append([time.monotonic()-start, list(m.data)]), 10),
    node.create_subscription(Float64MultiArray, '/rc_debug', lambda m: diagnostics.append([time.monotonic()-start, list(m.data)]), 10),
    node.create_subscription(LaserScan, '/scan', lambda m: scans.append(time.monotonic()-start), qos_profile_sensor_data),
]
while time.monotonic()-start < 20:
    rclpy.spin_once(node, timeout_sec=0.1)
window = [row for row in encoders if row[0] >= 5]
summary = {
    'encoder_samples': len(encoders),
    'first_counts': encoders[0][1] if encoders else None,
    'last_counts': encoders[-1][1] if encoders else None,
    'range_after_first_5s': [max(row[1][i] for row in window)-min(row[1][i] for row in window) for i in (0,1)] if window else None,
    'diagnostic_samples': len(diagnostics),
    'last_diagnostic': diagnostics[-1][1] if diagnostics else None,
    'max_absolute_command_pwm_duty': {str(i): max(abs(row[1][i]) for row in diagnostics) for i in (3,4,6,7,8,9)} if diagnostics else None,
    'cmd_vel_publishers': node.count_publishers('/cmd_vel'),
    'scan_samples':len(scans),
    'max_scan_arrival_gap_s':max((b-a for a,b in zip(scans,scans[1:])), default=None),
}
result = {'summary':summary, 'encoders':encoders, 'diagnostics':diagnostics}
path = '/home/mirs2601/mirs260x_migration/logs/stationary-resume-20261013-'+time.strftime('%H%M%S')+'.json'
with open(path,'w') as output:
    json.dump(result,output,indent=2)
print(json.dumps({'summary':summary,'saved':path}),flush=True)
node.destroy_node()
rclpy.shutdown()


