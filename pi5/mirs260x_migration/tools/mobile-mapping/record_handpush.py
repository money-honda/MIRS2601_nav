import rclpy,csv,time,json
from std_msgs.msg import Int32MultiArray
rclpy.init(); n=rclpy.create_node('encoder_handpush_record')
f=open('logs/encoder-handpush-20261008.csv','w',newline=''); w=csv.writer(f); w.writerow(['elapsed_s','left','right']); start=time.monotonic()
def cb(m):
 if len(m.data)>=2:
  w.writerow([time.monotonic()-start,*m.data[:2]]); f.flush()
n.create_subscription(Int32MultiArray,'/encoder',cb,10)
try:rclpy.spin(n)
except KeyboardInterrupt:pass
finally:f.close();n.destroy_node();rclpy.shutdown()
