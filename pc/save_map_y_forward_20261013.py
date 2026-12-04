import json
import os
import re
import subprocess
from pathlib import Path
import rclpy
from slam_toolbox.srv import SerializePoseGraph

name = os.environ.get('MAP_SAVE_NAME','after_aux_power_recovery')
if not re.fullmatch('[a-z0-9_]+',name):
    raise RuntimeError('Invalid map save name')
base = '/home/mirs2601/mirs260x_migration/maps/mobile-20261013-y-forward/'+name
saved = subprocess.run(['ros2','run','nav2_map_server','map_saver_cli','-f',base,'--ros-args','-p','save_map_timeout:=10.0'],capture_output=True,text=True,timeout=25)
if saved.returncode:
    raise RuntimeError('Map save failed: '+saved.stdout[-1200:]+saved.stderr[-1200:])
rclpy.init()
node = rclpy.create_node('save_aux_power_recovered_graph')
client = node.create_client(SerializePoseGraph,'/slam_toolbox/serialize_map')
if not client.wait_for_service(timeout_sec=5):
    raise RuntimeError('Graph save service unavailable')
request = SerializePoseGraph.Request()
request.filename = base
future = client.call_async(request)
rclpy.spin_until_future_complete(node,future,timeout_sec=10)
if not future.done() or future.exception() or future.result().result != 0:
    raise RuntimeError('Graph save did not succeed')
print(json.dumps({'saved_base':base,'serialize_result':future.result().result,
                  'sizes_bytes':{ext:Path(base+ext).stat().st_size for ext in ('.pgm','.yaml','.posegraph','.data')},
                  'map_saver_log':(saved.stdout+saved.stderr)[-900:]}))
node.destroy_node()
rclpy.shutdown()



