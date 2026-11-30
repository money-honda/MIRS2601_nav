import rclpy,time,json
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
rclpy.init();n=rclpy.create_node('lidar_pair_receiver');f=open('logs/lidar-pi-stable-receive.jsonl','w');count=0
def cb(m):
 global count
 f.write(json.dumps({'t':m.header.stamp.sec*1000000000+m.header.stamp.nanosec,'ranges':list(m.ranges)})+'\n');count+=1
n.create_subscription(LaserScan,'/scan',cb,qos_profile_sensor_data)
end=time.monotonic()+15
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.2)
f.close();print('received',count);n.destroy_node();rclpy.shutdown()
