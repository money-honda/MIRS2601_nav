import rclpy,time,csv,json,statistics,datetime
from std_msgs.msg import Int32MultiArray,Float64MultiArray
rclpy.init();n=rclpy.create_node('encoder_stationary_record');rows=[];diag=[];start=time.monotonic();tag=datetime.datetime.now().strftime('%Y%m%d-%H%M%S');base='logs/encoder-stationary-'+tag
f=open(base+'.csv','w',newline='');w=csv.writer(f);w.writerow(['elapsed_s','left_count','right_count'])
def cb(m):
 if len(m.data)>=2:
  row=[time.monotonic()-start,int(m.data[0]),int(m.data[1])];rows.append(row);w.writerow(row)
n.create_subscription(Int32MultiArray,'/encoder',cb,10)
n.create_subscription(Float64MultiArray,'/rc_debug',lambda m:diag.append(list(m.data)),10)
next_report=30
while time.monotonic()-start<120:
 rclpy.spin_once(n,timeout_sec=.1)
 if time.monotonic()-start>=next_report:
  f.flush();print(json.dumps({'elapsed_s':round(time.monotonic()-start,1),'samples':len(rows),'first':rows[0][1:] if rows else None,'last':rows[-1][1:] if rows else None}),flush=True);next_report+=30
f.close()
r={'csv':base+'.csv','samples':len(rows),'elapsed_s':time.monotonic()-start,'diagnostic_samples':len(diag),'motor_output_nonzero_samples':sum(any(x!=0 for x in z[3:5]+z[6:10]) for z in diag if len(z)>=10),'sides':{}}
for i,name in ((1,'left'),(2,'right')):
 v=[x[i] for x in rows];d=[b-a for a,b in zip(v,v[1:])]
 r['sides'][name]={'first':v[0],'last':v[-1],'net_change':v[-1]-v[0],'min':min(v),'max':max(v),'changed_intervals':sum(x!=0 for x in d),'positive_intervals':sum(x>0 for x in d),'negative_intervals':sum(x<0 for x in d),'absolute_change_sum':sum(abs(x) for x in d),'max_interval_change':max(map(abs,d))}
r['bins_30s']=[]
for k in range(4):
 a=[x for x in rows if 30*k<=x[0]<30*(k+1)]
 r['bins_30s'].append({'interval_s':[30*k,30*(k+1)],'samples':len(a),'left_change':a[-1][1]-a[0][1] if a else None,'right_change':a[-1][2]-a[0][2] if a else None})
open(base+'.json','w').write(json.dumps(r,indent=2));print('RESULT '+json.dumps(r),flush=True);n.destroy_node();rclpy.shutdown()
