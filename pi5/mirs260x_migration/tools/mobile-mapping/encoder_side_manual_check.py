import rclpy,time,json,csv
from pathlib import Path
from datetime import datetime
from std_msgs.msg import Int32MultiArray,Float64MultiArray
rclpy.init();n=rclpy.create_node('encoder_side_manual_check')
start=time.monotonic();samples=[];diagnostics=[]
p=Path('logs')/('encoder-side-manual-'+datetime.now().strftime('%Y%m%d-%H%M%S')+'.csv')
f=p.open('w',newline='');w=csv.writer(f);w.writerow(['elapsed_s','count_0','count_1'])
def enc(m):
    if len(m.data)<2:return
    row=[round(time.monotonic()-start,4),int(m.data[0]),int(m.data[1])];samples.append(row);w.writerow(row);f.flush()
def diag(m):
    if len(m.data)>=12:diagnostics.append(list(m.data))
n.create_subscription(Int32MultiArray,'/encoder',enc,10)
n.create_subscription(Float64MultiArray,'/rc_debug',diag,10)
try:
    while time.monotonic()-start<10:rclpy.spin_once(n,timeout_sec=.05)
    if len(samples)<10 or time.monotonic()-start-samples[-1][0]>.5:raise RuntimeError('No fresh encoder stream')
    print(json.dumps({'baseline':samples[-1][1:],'stationary_range':[max(s[i] for s in samples)-min(s[i] for s in samples) for i in (1,2)],'cmd_publishers':n.count_publishers('/cmd_vel'),'diagnostic':diagnostics[-1] if diagnostics else None,'csv':str(p)}),flush=True)
    last=time.monotonic()
    while time.monotonic()-start<600:
        rclpy.spin_once(n,timeout_sec=.1)
        if time.monotonic()-last>=5:
            print(json.dumps({'elapsed_s':round(time.monotonic()-start,1),'counts':samples[-1][1:] if samples else None,'age_s':round(time.monotonic()-start-samples[-1][0],2) if samples else None}),flush=True);last=time.monotonic()
except KeyboardInterrupt:pass
finally:
    f.close()
    print(json.dumps({'samples':len(samples),'first':samples[0] if samples else None,'last':samples[-1] if samples else None,'csv':str(p)}),flush=True)
    n.destroy_node()
    if rclpy.ok():rclpy.shutdown()
