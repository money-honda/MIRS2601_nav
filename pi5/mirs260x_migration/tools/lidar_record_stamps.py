import rclpy,time,json
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
rclpy.init();n=rclpy.create_node('lidar_stamp_recorder');stamps=[]
n.create_subscription(LaserScan,'/scan',lambda m:stamps.append(m.header.stamp.sec*1000000000+m.header.stamp.nanosec),qos_profile_sensor_data)
end=time.monotonic()+20
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
open('logs/pi-stamps-20261007.json','w').write(json.dumps(stamps));print('Pi stamps',len(stamps),flush=True)
n.destroy_node();rclpy.shutdown()
