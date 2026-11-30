"""Publish /map_dynamic; keep SLAM /map unchanged for pose estimation."""
import copy,time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy,qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer,TransformListener,TransformException
from map_clear_evidence import ClearEvidence
from scan_projection import planar_pose

class DynamicMap(Node):
    def __init__(self):
        super().__init__('dynamic_map')
        self.filter=ClearEvidence(10.0); self.map=None; self.pending=None; self.last=0.0;self.last_publish=0.0
        self.map_session=self.get_clock().now().to_msg()
        self.buffer=Buffer(); self.listener=TransformListener(self.buffer,self)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.pub=self.create_publisher(OccupancyGrid,'/map_dynamic',qos)
        self.create_subscription(OccupancyGrid,'/map',self.map_callback,qos)
        self.create_subscription(LaserScan,'/scan_mapping',self.scan_callback,qos_profile_sensor_data)
        self.create_timer(.1,self.process)
    def map_callback(self,msg):
        self.map=msg; p=msg.info.origin.position; q=msg.info.origin.orientation
        if abs(q.z)>1e-6 or abs(q.w-1)>1e-6:
            self.get_logger().error('Rotated grid origin unsupported'); self.map=None; return
        self.filter.configure(msg.info.width,msg.info.height,msg.info.resolution,p.x,p.y)
        self.publish()
    def scan_callback(self,msg): self.pending=(msg,time.monotonic())
    def publish(self):
        msg=copy.deepcopy(self.map); msg.header.stamp=self.get_clock().now().to_msg()
        # Stable across map expansion; changes when mapping/reset starts anew.
        msg.info.map_load_time=self.map_session
        msg.data=self.filter.apply(msg.data); self.pub.publish(msg);self.last_publish=time.monotonic()
    def process(self):
        if self.map is None:return
        # Re-publish the last accepted map while moving; no new scan evidence.
        if self.pending is None:
            if time.monotonic()-self.last_publish>=.5:self.publish()
            return
        if time.monotonic()-self.last<.5:return
        scan,received=self.pending
        if time.monotonic()-received>1: self.pending=None; return
        try:
            tf=self.buffer.lookup_transform(self.map.header.frame_id,scan.header.frame_id,rclpy.time.Time.from_msg(scan.header.stamp))
        except TransformException: return
        self.pending=None; self.last=time.monotonic()
        stamp=scan.header.stamp.sec+scan.header.stamp.nanosec*1e-9
        self.filter.observe(self.map.data,planar_pose(tf.transform),scan.ranges,
                            scan.angle_min,scan.angle_increment,scan.range_min,scan.range_max,stamp)
        self.publish()

def main():
    rclpy.init(); node=DynamicMap()
    try: rclpy.spin(node)
    finally: node.destroy_node(); rclpy.shutdown()
if __name__=='__main__': main()
