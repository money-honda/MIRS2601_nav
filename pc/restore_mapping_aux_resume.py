import json
import math
import time
from pathlib import Path
import rclpy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32MultiArray, Float64MultiArray
from rcl_interfaces.srv import GetParameters
from slam_toolbox.srv import Pause, SerializePoseGraph, DeserializePoseGraph
from rclpy.qos import qos_profile_sensor_data

root = Path('/home/mirs2601/mirs260x_migration')
baseline = json.loads((root/'maps/mobile-20261011/after_reverse_60cm-verification.json').read_text())
map_odom = next(row['transform'] for row in baseline['transforms'] if row['header']['frame_id']=='map' and row['child_frame_id']=='odom')
odom_base = baseline['last_odom']['pose']['pose']
def yaw(q):
    return math.atan2(2*(q['w']*q['z']+q.get('x',0)*q.get('y',0)),1-2*(q.get('y',0)**2+q['z']**2))
angle = yaw(map_odom['rotation'])
p = odom_base['position']
guess = [map_odom['translation']['x']+math.cos(angle)*p['x']-math.sin(angle)*p['y'],
         map_odom['translation']['y']+math.sin(angle)*p['x']+math.cos(angle)*p['y'],
         yaw(odom_base['orientation'])+angle]
graph = root/'maps/mobile-20261011/after_reverse_60cm'
for ext in ('.posegraph','.data'):
    if not Path(str(graph)+ext).is_file():
        raise RuntimeError('Saved graph component missing')
rclpy.init()
node = rclpy.create_node('restore_mapping_after_aux_power')
encoders, diagnostics, odometry, poses, scans = [], [], [], [], []
subscriptions = [
    node.create_subscription(Int32MultiArray,'/encoder',lambda m:encoders.append((time.monotonic(),list(m.data))),10),
    node.create_subscription(Float64MultiArray,'/rc_debug',lambda m:diagnostics.append(list(m.data)),10),
    node.create_subscription(Odometry,'/odom',lambda m:odometry.append(m),10),
    node.create_subscription(PoseWithCovarianceStamped,'/pose',lambda m:poses.append((time.monotonic(),m)),10),
    node.create_subscription(LaserScan,'/scan',lambda m:scans.append(time.monotonic()),qos_profile_sensor_data),
]
def call(service, kind, request):
    client = node.create_client(kind,service)
    if not client.wait_for_service(timeout_sec=5):
        raise RuntimeError('Service unavailable: '+service)
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node,future,timeout_sec=10)
    if not future.done() or future.exception():
        raise RuntimeError('Service did not complete: '+service)
    response = future.result()
    node.destroy_client(client)
    return response
def paused():
    request = GetParameters.Request()
    request.names = ['paused_new_measurements']
    return call('/slam_toolbox/get_parameters',GetParameters,request).values[0].bool_value
start = time.monotonic()
while time.monotonic()-start < 8:
    rclpy.spin_once(node,timeout_sec=0.1)
recent = [row for stamp,row in encoders if stamp > time.monotonic()-3]
if not recent or not odometry or not diagnostics or len(scans)<40:
    raise RuntimeError('Current encoder/odom/diagnostic/scan input is insufficient')
ranges = [max(row[i] for row in recent)-min(row[i] for row in recent) for i in (0,1)]
if max(ranges)>8 or node.count_publishers('/cmd_vel') or any(row[i] != 0 for row in diagnostics for i in (3,4,6,7,8,9)):
    raise RuntimeError('Robot input is not stationary or unexpected motor command exists')
if not paused():
    raise RuntimeError('Mapping is not paused; restore postponed')
backup = root/('maps/mobile-20261011/before_aux_pose_recovery-'+time.strftime('%H%M%S'))
save_request = SerializePoseGraph.Request()
save_request.filename = str(backup)
if call('/slam_toolbox/serialize_map',SerializePoseGraph,save_request).result != 0:
    raise RuntimeError('Current graph backup failed')
load_request = DeserializePoseGraph.Request()
load_request.filename = str(graph)
load_request.match_type = DeserializePoseGraph.Request.START_AT_GIVEN_POSE
load_request.initial_pose.x, load_request.initial_pose.y, load_request.initial_pose.theta = guess
call('/slam_toolbox/deserialize_map',DeserializePoseGraph,load_request)
if not paused():
    raise RuntimeError('Unexpected unpaused state after graph load')
resumed = time.monotonic()
call('/slam_toolbox/pause_new_measurements',Pause,Pause.Request())
if paused():
    raise RuntimeError('Mapping did not resume')
while time.monotonic()-resumed < 12:
    rclpy.spin_once(node,timeout_sec=0.1)
new_poses = [m for stamp,m in poses if stamp>=resumed]
report = {'saved_graph':str(graph),'backup_graph':str(backup),
          'initial_map_pose_estimate':guess,'estimate_basis':'previous saved map->odom->base pose; user confirms robot position/orientation unchanged',
          'encoder_counts_before_load':encoders[0][1],'encoder_counts_after':encoders[-1][1],
          'recent_encoder_ranges_before_load':ranges,'scan_messages':len(scans),
          'new_pose_messages':len(new_poses),'paused_new_measurements':paused()}
if new_poses:
    pose = new_poses[-1].pose.pose
    estimate = [pose.position.x,pose.position.y,math.atan2(2*pose.orientation.w*pose.orientation.z,1-2*pose.orientation.z**2)]
    report['matched_map_pose'] = estimate
    report['pose_difference_from_guess_m'] = math.hypot(estimate[0]-guess[0],estimate[1]-guess[1])
    report['yaw_difference_from_guess_rad'] = math.atan2(math.sin(estimate[2]-guess[2]),math.cos(estimate[2]-guess[2]))
    valid = report['pose_difference_from_guess_m']<0.30 and abs(report['yaw_difference_from_guess_rad'])<math.radians(15)
else:
    valid = False
report['pose_match_within_recovery_bounds'] = valid
if not valid and not paused():
    call('/slam_toolbox/pause_new_measurements',Pause,Pause.Request())
    report['paused_new_measurements'] = paused()
output = root/('logs/mapping-aux-recovery-20261011-'+time.strftime('%H%M%S')+'.json')
output.write_text(json.dumps(report,indent=2))
print(json.dumps({'saved':str(output),**report}),flush=True)
node.destroy_node()
rclpy.shutdown()
