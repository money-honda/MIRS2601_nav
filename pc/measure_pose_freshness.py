"""Read-only TF timing and delivery measurements; no velocity publishers."""
import json,time,collections,statistics
import rclpy
from tf2_ros import Buffer,TransformListener,TransformException
from tf2_msgs.msg import TFMessage
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

rclpy.init();node=rclpy.create_node('read_only_pose_freshness')
buffer=Buffer();listener=TransformListener(buffer,node)
received=collections.defaultdict(list);queried=collections.defaultdict(list);arrivals=collections.defaultdict(list)
errors=collections.Counter();scan_ages=[]
def age(stamp):return (node.get_clock().now().nanoseconds-stamp.sec*10**9-stamp.nanosec)*1e-9
def tf(msg):
    now=time.monotonic()
    for value in msg.transforms:
        key=value.header.frame_id+'->'+value.child_frame_id
        received[key].append(age(value.header.stamp));arrivals[key].append(now)
node.create_subscription(TFMessage,'/tf',tf,100)
node.create_subscription(LaserScan,'/scan',lambda msg:scan_ages.append(age(msg.header.stamp)),qos_profile_sensor_data)
end=time.monotonic()+20;warm=time.monotonic()+2;last=0.
while time.monotonic()<end:
    rclpy.spin_once(node,timeout_sec=.01)
    if time.monotonic()<warm or time.monotonic()-last<.05:continue
    last=time.monotonic()
    for target,source in [('map','odom'),('odom','base_link'),('map','base_link')]:
        key=target+'->'+source
        try:queried[key].append(age(buffer.lookup_transform(target,source,rclpy.time.Time()).header.stamp))
        except TransformException:errors[key]+=1
def summary(values):
    s=sorted(values)
    return {'count':len(s),'min':min(s),'median':statistics.median(s),'p95':s[int((len(s)-1)*.95)],'max':max(s),'older_than_500ms':sum(v>.5 for v in s),'future_more_than_100ms':sum(v<-.1 for v in s)} if s else None
gaps={key:summary([b-a for a,b in zip(values,values[1:])]) for key,values in arrivals.items()}
print(json.dumps({'tf_age_on_arrival':{k:summary(v) for k,v in received.items()},'tf_age_on_query':{k:summary(v) for k,v in queried.items()},'arrival_gaps':gaps,'scan_age':summary(scan_ages),'lookup_errors':dict(errors)},ensure_ascii=False))
node.destroy_node();rclpy.shutdown()
