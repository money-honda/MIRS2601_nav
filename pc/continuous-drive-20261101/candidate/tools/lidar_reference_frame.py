"""Stopped-only SLAM input plus explicitly unmeasured PWM/time odometry.

Raw/filtered obstacle scans remain live. Never subscribes to /cmd_vel or sends
motor commands. With encoders enabled, the existing wheel odometry owns TF.
"""
import json,math,time
from collections import deque
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String,Float64MultiArray
from geometry_msgs.msg import TransformStamped,Twist
from tf2_ros import TransformBroadcaster
from encoder_runtime import USE_ENCODERS
from stopped_mapping_core import StoppedMapping
from stopped_mapping_settings import STOPPED_ONLY_MAPPING,SETTINGS_ID


class ReferenceFrame(Node):
    def __init__(self):
        super().__init__('lidar_reference_frame')
        self.declare_parameter('initial_yaw',math.pi/2)
        yaw=self.get_parameter('initial_yaw').value
        if not math.isfinite(yaw):raise ValueError('Invalid initial yaw')
        self.model=StoppedMapping(yaw,USE_ENCODERS);self.scans=deque(maxlen=12)
        self.scan_output=self.create_publisher(LaserScan,'/scan_mapping',qos_profile_sensor_data)
        self.status=self.create_publisher(String,'/mapping_pause/status',10)
        self.last_scan_ns=0;self.sent=0;self.dropped=0;self.last_reason='waiting_output'
        self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        self.create_subscription(Twist,'/cmd_vel_safe',self.on_safe,10)
        self.create_subscription(Float64MultiArray,'/rc_debug',self.on_diag,10)
        self.output=self.tf=None
        if not USE_ENCODERS:
            self.output=self.create_publisher(Odometry,'/odom',10);self.tf=TransformBroadcaster(self)
        else:self.create_subscription(Odometry,'/odom',self.on_odom,10)
        self.create_timer(.05,self.tick)

    def now(self):return self.get_clock().now().nanoseconds*1e-9
    def on_safe(self,msg):self.model.safe_sample((msg.linear.x,msg.angular.z),self.now())
    def on_diag(self,msg):self.model.diagnostic(msg.data,self.now())
    def on_odom(self,msg):self.model.wheel_sample(msg.twist.twist.linear.x,msg.twist.twist.angular.z,self.now())
    def on_scan(self,msg):
        values=(msg.angle_min,msg.angle_increment,msg.range_min,msg.range_max,msg.time_increment)
        if (not 90<=len(msg.ranges)<=20000 or not all(math.isfinite(v) for v in values) or
                msg.time_increment<0 or abs(msg.angle_increment)<1e-9 or msg.range_max<=msg.range_min):
            self.dropped+=1;self.last_reason='invalid_scan';return
        self.scans.append(msg)

    def tick(self):
        clock=self.get_clock().now();now=clock.nanoseconds*1e-9
        unique=(all(self.count_publishers(topic)==1 for topic in ('/scan','/cmd_vel_safe','/rc_debug','/scan_mapping')) and
                (not USE_ENCODERS or self.count_publishers('/odom')==1))
        if not unique:self.model.safe=self.model.diag=None;self.model.still_since=None
        self.model.advance(now)
        if self.output is not None:
            msg=Odometry();msg.header.stamp=clock.to_msg();msg.header.frame_id='odom';msg.child_frame_id='base_link'
            msg.pose.pose.position.x=self.model.x;msg.pose.pose.position.y=self.model.y
            msg.pose.pose.orientation.z=math.sin(self.model.a/2);msg.pose.pose.orientation.w=math.cos(self.model.a/2)
            msg.twist.twist.linear.x=self.model.v;msg.twist.twist.angular.z=self.model.w
            for i in (0,7):msg.pose.covariance[i]=self.model.position_variance
            msg.pose.covariance[35]=self.model.yaw_variance
            for i in (14,21,28):msg.pose.covariance[i]=1e6
            msg.twist.covariance[0]=.04;msg.twist.covariance[35]=.25
            for i in (7,14,21,28):msg.twist.covariance[i]=1e6
            self.output.publish(msg)
            tf=TransformStamped();tf.header=msg.header;tf.child_frame_id='base_link'
            tf.transform.translation.x=self.model.x;tf.transform.translation.y=self.model.y
            tf.transform.rotation=msg.pose.pose.orientation;self.tf.sendTransform(tf)
        while self.scans:
            scan=self.scans[0];stamp=scan.header.stamp.sec+scan.header.stamp.nanosec*1e-9
            duration=max(0.,scan.time_increment*(len(scan.ranges)-1))
            allowed,reason=self.model.admit(stamp,stamp+duration,now)
            self.last_reason=reason
            if reason=='holding_scan' or (reason=='future_scan' and stamp<=now+.1):break
            self.scans.popleft()
            if (allowed or not STOPPED_ONLY_MAPPING) and stamp*1e9>self.last_scan_ns:
                self.scan_output.publish(scan);self.sent+=1
                self.last_scan_ns=scan.header.stamp.sec*10**9+scan.header.stamp.nanosec
            else:self.dropped+=1
        known,moving,reason=self.model._state(now)
        status={'enabled':STOPPED_ONLY_MAPPING,'settings_id':SETTINGS_ID,'state':self.last_reason,
                'outputs_fresh':known and unique,'moving':moving,'stationary_since_ns':int(self.model.still_since*1e9) if self.model.still_since is not None else None,
                'last_published_scan_ns':self.last_scan_ns,'published_scans':self.sent,'dropped_scans':self.dropped,
                'encoder_enabled':USE_ENCODERS,'odometry_source':'wheel' if USE_ENCODERS else 'pwm_time_prediction',
                'actual_motion_measured':USE_ENCODERS,'predicted_linear_mps':self.model.v,'predicted_angular_rps':self.model.w}
        msg=String();msg.data=json.dumps(status,allow_nan=False);self.status.publish(msg)


def main():
    rclpy.init();node=ReferenceFrame()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
