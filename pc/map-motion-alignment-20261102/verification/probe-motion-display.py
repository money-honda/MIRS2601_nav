import sys,time,json,collections
sys.path.insert(0,'/home/mirs2601/mirs260x_migration/updates/map-motion-display-20261102/candidate/tools')
sys.path.insert(1,'/home/mirs2601/mirs260x_migration/tools')
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer,TransformListener
from scan_projection import planar_pose
from scan_display_projection import project_motion_scan,scan_timing
rclpy.init();n=rclpy.create_node('map_motion_display_probe');b=Buffer();l=TransformListener(b,n)
queue=collections.deque(maxlen=10);s=n.create_subscription(LaserScan,'/scan',lambda msg:queue.append(msg),qos_profile_sensor_data)
def lookup(t,s,ns):return planar_pose(b.lookup_transform(t,s,rclpy.time.Time(nanoseconds=ns)).transform)
end=time.monotonic()+7;errors=collections.Counter();ok=0;maxage=0;examples={}
while time.monotonic()<end:
 rclpy.spin_once(n,timeout_sec=.01)
 for scan in list(queue):
  start,finish=scan_timing(scan);age=(n.get_clock().now().nanoseconds-start)*1e-9
  try:
   p=project_motion_scan(scan,lookup)
   ok+=1;maxage=max(age,maxage);queue.remove(scan)
  except Exception as e:
   errors[type(e).__name__]+=1;examples[type(e).__name__]=str(e)
print(json.dumps({'ok':ok,'maxage':maxage,'errors':dict(errors),'examples':examples},ensure_ascii=False))
n.destroy_node();rclpy.shutdown()
