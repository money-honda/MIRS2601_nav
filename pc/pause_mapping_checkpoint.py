import json
import os
import time
from pathlib import Path
import rclpy
from rcl_interfaces.srv import GetParameters
from slam_toolbox.srv import Pause

rclpy.init()
node = rclpy.create_node('pause_mapping_checkpoint')
def call(service, kind, request):
    client = node.create_client(kind, service)
    if not client.wait_for_service(timeout_sec=5):
        raise RuntimeError('Service unavailable: '+service)
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=10)
    if not future.done() or future.exception():
        raise RuntimeError('Service failed: '+service)
    result = future.result()
    node.destroy_client(client)
    return result

def paused():
    request = GetParameters.Request()
    request.names = ['paused_new_measurements']
    values = call('/slam_toolbox/get_parameters', GetParameters, request).values
    if len(values) != 1 or values[0].type != 1:
        raise RuntimeError('Pause state unavailable')
    return values[0].bool_value

before = paused()
if not before:
    call('/slam_toolbox/pause_new_measurements', Pause, Pause.Request())
if not paused():
    raise RuntimeError('Mapping pause not confirmed')
report = {'paused_before': before, 'paused_new_measurements': True,
          'cmd_vel_publishers': node.count_publishers('/cmd_vel'),
          'map_checkpoint': 'maps/mobile-20261011/'+os.environ.get('MAP_CHECKPOINT_NAME','after_aux_forward_60cm'),
          'reason': os.environ.get('MAP_CHECKPOINT_REASON','User cannot clear space to change heading; movement trial complete.')}
path = Path('/home/mirs2601/mirs260x_migration/logs/mapping-checkpoint-paused-20261011.json')
path.write_text(json.dumps(report, indent=2))
print(json.dumps(report))
node.destroy_node()
rclpy.shutdown()
