import json
import math
import time
from pathlib import Path
import rclpy
from rcl_interfaces.srv import GetParameters
from slam_toolbox.srv import Pause

root = Path('/home/mirs2601/mirs260x_migration')
snapshot = json.loads((root/'maps/mobile-20261011/after_aux_pose_check-verification.json').read_text())
recovery = json.loads((root/'logs/mapping-aux-recovery-20261011-175454.json').read_text())
guess = recovery['initial_map_pose_estimate']
tf = next(row['transform'] for row in snapshot['transforms'] if row['header']['frame_id']=='map' and row['child_frame_id']=='odom')
pose = snapshot['last_odom']['pose']['pose']
def yaw(q):
    return math.atan2(2*(q['w']*q['z']+q.get('x',0)*q.get('y',0)),1-2*(q.get('y',0)**2+q['z']**2))
angle = yaw(tf['rotation'])
p = pose['position']
matched = [tf['translation']['x']+math.cos(angle)*p['x']-math.sin(angle)*p['y'],
           tf['translation']['y']+math.sin(angle)*p['x']+math.cos(angle)*p['y'],
           angle+yaw(pose['orientation'])]
distance = math.hypot(matched[0]-guess[0],matched[1]-guess[1])
heading = math.atan2(math.sin(matched[2]-guess[2]),math.cos(matched[2]-guess[2]))
if distance>0.05 or abs(heading)>math.radians(5) or len(snapshot['graph_nodes']) != 4:
    raise RuntimeError('Recovered transform or graph is outside the expected bounds; keep mapping paused')
rclpy.init()
node = rclpy.create_node('validate_aux_mapping_alignment')
def call(service, kind, request):
    client = node.create_client(kind,service)
    if not client.wait_for_service(timeout_sec=5):
        raise RuntimeError('Service unavailable: '+service)
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node,future,timeout_sec=10)
    if not future.done() or future.exception():
        raise RuntimeError('Service failure: '+service)
    response = future.result()
    node.destroy_client(client)
    return response
def paused():
    request = GetParameters.Request()
    request.names = ['paused_new_measurements']
    return call('/slam_toolbox/get_parameters',GetParameters,request).values[0].bool_value
if node.count_publishers('/cmd_vel'):
    raise RuntimeError('Unexpected command publisher')
if paused():
    call('/slam_toolbox/pause_new_measurements',Pause,Pause.Request())
if paused():
    raise RuntimeError('Mapping has not resumed')
report = {'source_snapshot':'after_aux_pose_check-verification.json', 'graph_nodes':snapshot['graph_nodes'],
          'initial_map_pose_estimate':guess,'matched_map_pose_from_tf':matched,
          'difference_from_initial_estimate_m':distance,'heading_difference_rad':heading,
          'paused_new_measurements':False,
          'note':'Graph node 3 and map->odom transform confirm matching. Initial observer received no /pose after its post-unpause time boundary; a timing race is a possible explanation, not independently proved. Graph was not reloaded again.'}
output = root/('logs/mapping-aux-alignment-20261011-'+time.strftime('%H%M%S')+'.json')
output.write_text(json.dumps(report,indent=2))
print(json.dumps({'saved':str(output),**report}))
node.destroy_node()
rclpy.shutdown()
