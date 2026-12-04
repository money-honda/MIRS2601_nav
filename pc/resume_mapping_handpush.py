import json
from pathlib import Path
import rclpy
from rcl_interfaces.srv import GetParameters
from slam_toolbox.srv import Pause

rclpy.init()
node = rclpy.create_node('resume_mapping_handpush')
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
if node.count_publishers('/cmd_vel'):
    raise RuntimeError('Unexpected command publisher')
before = paused()
if before:
    call('/slam_toolbox/pause_new_measurements', Pause, Pause.Request())
if paused():
    raise RuntimeError('Mapping did not resume')
print(json.dumps({'paused_before':before,'paused_new_measurements':False,'cmd_vel_publishers':0}),flush=True)
node.destroy_node()
rclpy.shutdown()
