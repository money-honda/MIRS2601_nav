"""Unmeasured fixed odom reference, leaving motion estimation to laser SLAM.

This is not wheel or laser odometry. Its covariance is deliberately unknown.
No encoder or velocity subscriptions; no motor command publisher.
"""
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class ReferenceFrame(Node):
    def __init__(self):
        super().__init__('lidar_reference_frame')
        self.declare_parameter('initial_yaw',math.pi/2)
        self.yaw=self.get_parameter('initial_yaw').value
        if not math.isfinite(self.yaw):raise ValueError('Invalid initial yaw')
        self.output=self.create_publisher(Odometry,'/odom',10)
        self.tf=TransformBroadcaster(self)
        self.create_timer(.05,self.tick)
    def tick(self):
        msg=Odometry();msg.header.stamp=self.get_clock().now().to_msg()
        msg.header.frame_id='odom';msg.child_frame_id='base_link'
        msg.pose.pose.orientation.z=math.sin(self.yaw/2)
        msg.pose.pose.orientation.w=math.cos(self.yaw/2)
        for i in (0,7,14,21,28,35):
            msg.pose.covariance[i]=1e6;msg.twist.covariance[i]=1e6
        self.output.publish(msg)
        tf=TransformStamped();tf.header=msg.header;tf.child_frame_id='base_link'
        tf.transform.rotation=msg.pose.pose.orientation
        self.tf.sendTransform(tf)


def main():
    rclpy.init();node=ReferenceFrame()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
