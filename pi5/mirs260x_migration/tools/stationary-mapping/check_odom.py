import rclpy,time,json
from std_msgs.msg import Int32MultiArray,Float32MultiArray,Float64MultiArray
from nav_msgs.msg import Odometry
rclpy.init();n=rclpy.create_node('mapping_stationary_check');enc=[];odom=[];diag=[]
n.create_subscription(Int32MultiArray,'/encoder',lambda m:enc.append(list(m.data)),10)
n.create_subscription(Odometry,'/odom',lambda m:odom.append([m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w,m.twist.twist.linear.x,m.twist.twist.angular.z]),10)
n.create_subscription(Float64MultiArray,'/rc_debug',lambda m:diag.append(list(m.data)),10)
end=time.monotonic()+12
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
result={'encoder_samples':len(enc),'encoder_first':enc[:1],'encoder_last':enc[-1:],'encoder_unique':len({tuple(x) for x in enc}),'odom_samples':len(odom),'odom_first':odom[:1],'odom_last':odom[-1:],'odom_unique':len({tuple(x) for x in odom}),'diag_samples':len(diag),'diag_last':diag[-1:]}
print(json.dumps(result));open('logs/mapping-stationary-check-20261007.json','w').write(json.dumps(result,indent=2));n.destroy_node();rclpy.shutdown()
