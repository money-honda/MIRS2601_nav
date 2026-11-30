import json,rclpy
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
rclpy.init();n=rclpy.create_node('lidar_ssh_stream')
def cb(m):print(json.dumps(message_to_ordereddict(m)),flush=True)
n.create_subscription(LaserScan,'/scan',cb,qos_profile_sensor_data)
rclpy.spin(n)
