import rclpy,time,json
from std_msgs.msg import Int32MultiArray
from pathlib import Path
rclpy.init();n=rclpy.create_node('handpush_recheck');e=[]
n.create_subscription(Int32MultiArray,'/encoder',lambda m:e.append([time.monotonic(),list(m.data)]),10)
b=time.monotonic();p=Path('logs/mapping-20261010/handpush-recheck-'+time.strftime('%H%M%S')+'.json')
while time.monotonic()-b<120:
 rclpy.spin_once(n,timeout_sec=.1)
 if e:p.write_text(json.dumps({'first':e[0][1],'last':e[-1][1],'delta':[e[-1][1][i]-e[0][1][i] for i in (0,1)],'samples':len(e),'trace':e}))
n.destroy_node();rclpy.shutdown()
