import json
import os
import time
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import MarkerArray
from tf2_msgs.msg import TFMessage
from rosidl_runtime_py.convert import message_to_ordereddict

rclpy.init()
node = rclpy.create_node('mapping_resume_observer')
maps, odometry, scans, transforms, graphs = [], [], [], {}, []
def transform(message):
    for item in message.transforms:
        transforms[(item.header.frame_id,item.child_frame_id)] = message_to_ordereddict(item)
subscriptions = [
    node.create_subscription(OccupancyGrid,'/map',lambda m:maps.append(m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)),
    node.create_subscription(Odometry,'/odom',lambda m:odometry.append(m),10),
    node.create_subscription(LaserScan,'/scan',lambda m:scans.append(time.monotonic()),qos_profile_sensor_data),
    node.create_subscription(TFMessage,'/tf',transform,10),
    node.create_subscription(TFMessage,'/tf_static',transform,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)),
    node.create_subscription(MarkerArray,'/slam_toolbox/graph_visualization',lambda m:graphs.append(m),10),
]
start=time.monotonic()
while time.monotonic()-start<20:
    rclpy.spin_once(node,timeout_sec=0.1)
root=Path('/home/mirs2601/mirs260x_migration/maps/mobile-20261013-y-forward')
root.mkdir(parents=True,exist_ok=True)
snapshot=os.environ.get('MAP_SNAPSHOT_NAME','resume_initial')
summary={
    'map_messages':len(maps),'odom_messages':len(odometry),'scan_messages':len(scans),
    'cmd_vel_publishers':node.count_publishers('/cmd_vel'),
    'tf_pairs':[list(key) for key in transforms],
    'transforms':list(transforms.values()),
    'last_odom':message_to_ordereddict(odometry[-1]) if odometry else None,
    'laser_geometry_status':'provisional previous settings x=0.005 y=-0.005 z=0.405 yaw=pi',
    'graph_nodes':[{'id':m.id,'x':m.pose.position.x,'y':m.pose.position.y} for m in graphs[-1].markers if m.ns=='slam_toolbox' and m.action==0] if graphs else None,
}
if maps:
    message=maps[-1]
    summary['map']={'width':message.info.width,'height':message.info.height,'resolution':message.info.resolution,'occupied':sum(x>65 for x in message.data),'free':sum(x==0 for x in message.data),'unknown':sum(x<0 for x in message.data),'stamp':message_to_ordereddict(message.header.stamp),'origin':message_to_ordereddict(message.info.origin)}
    new_map=message_to_ordereddict(message)
    reference=root/'resume_initial.json'
    if snapshot!='resume_initial' and reference.exists():
        old_map=json.loads(reference.read_text())
        old_info,new_info=old_map['info'],new_map['info']
        old_res,new_res=old_info['resolution'],new_info['resolution']
        old_origin,new_origin=old_info['origin'],new_info['origin']
        if abs(old_res-new_res)<1e-6 and old_origin['orientation']==new_origin['orientation']:
            dx=round((new_origin['position']['x']-old_origin['position']['x'])/new_res)
            dy=round((new_origin['position']['y']-old_origin['position']['y'])/new_res)
            newly_known,changed_known,overlap=0,0,0
            for index,value in enumerate(new_map['data']):
                x=index%new_info['width']+dx
                y=index//new_info['width']+dy
                old_value=old_map['data'][y*old_info['width']+x] if 0<=x<old_info['width'] and 0<=y<old_info['height'] else -1
                if value>=0 and old_value<0:newly_known+=1
                if value>=0 and old_value>=0:
                    overlap+=1
                    if value!=old_value:changed_known+=1
            residual=[new_origin['position']['x']-old_origin['position']['x']-dx*new_res,new_origin['position']['y']-old_origin['position']['y']-dy*new_res]
            summary['comparison_with_initial']={'origin_cell_offset':[dx,dy],'alignment_residual_m':residual,'comparison_is_approximate':any(abs(x)>1e-6 for x in residual),'newly_known_cells':newly_known,'newly_known_area_m2':newly_known*new_res*new_res,'changed_known_cells':changed_known,'overlapping_known_cells':overlap,'initial_known_cells':sum(x>=0 for x in old_map['data']),'current_known_cells':sum(x>=0 for x in new_map['data'])}
        else:
            summary['comparison_with_initial']={'status':'resolution or orientation differs; no direct comparison'}
    (root/(snapshot+'.json')).write_text(json.dumps(new_map))
else:
    summary['map']=None
(root/('resume-verification.json' if snapshot=='resume_initial' else snapshot+'-verification.json')).write_text(json.dumps(summary,indent=2))
print(json.dumps(summary),flush=True)
node.destroy_node()
rclpy.shutdown()



