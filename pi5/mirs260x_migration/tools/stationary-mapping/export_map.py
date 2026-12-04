import rclpy,json,time
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
rclpy.init();n=rclpy.create_node('stationary_map_export');got=[]
def cb(m):
 if not got:
  open('maps/stationary-20261007/lidar_stationary.json','w').write(json.dumps(message_to_ordereddict(m)));got.append(True);print('map',m.info.width,m.info.height,'occupied',sum(x>65 for x in m.data),'free',sum(x==0 for x in m.data),'unknown',sum(x<0 for x in m.data),flush=True)
n.create_subscription(OccupancyGrid,'/map',cb,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
end=time.monotonic()+10
while not got and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.2)
n.destroy_node();rclpy.shutdown()
