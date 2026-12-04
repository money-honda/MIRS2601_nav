"""Resume after obstacle clears; latch sensor/command faults until reset."""
import time,json
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer,TransformListener,TransformException
from scan_projection import planar_pose
from front_obstacle_logic import front_clear,StopGate,scan_points,scan_healthy
from robot_geometry import motion_clear,GEOMETRY
from live_scan_safety import LiveScan
from navigation_policy import POLICY_VERSION,MAX_LINEAR_SPEED,AVOID_DISTANCE,guarded_linear

class FrontStop(Node):
    def __init__(self):
        super().__init__('front_obstacle_stop')
        self.buffer=Buffer(); self.listener=TransformListener(self.buffer,self)
        self.command=Twist(); self.command_at=0.; self.scan_at=0.; self.clear=False
        self.reason='no_scan'; self.nearest=None; self.gate=StopGate(); self.pending=None
        self.points=[]; self.healthy=False; self.live=None
        self.output=self.create_publisher(Twist,'/cmd_vel_safe',10)
        self.status=self.create_publisher(String,'/front_stop/status',10)
        self.create_subscription(Twist,'/cmd_vel',self.on_command,10)
        self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        self.create_service(Trigger,'/front_stop/reset',self.reset)
        self.create_timer(.05,self.tick)
    def moving(self):
        c=self.command
        return abs(c.linear.x)>1e-6 or abs(c.angular.z)>1e-6
    def endpoints(self): return self.count_publishers('/cmd_vel')<=1 and self.count_publishers('/cmd_vel_safe')==1
    def fresh(self): return time.monotonic()-self.scan_at<.5
    def on_command(self,msg): self.command=msg; self.command_at=time.monotonic()
    def on_scan(self,msg): self.pending=(msg,time.monotonic())
    def reset(self,request,response):
        stationary=not self.moving() or time.monotonic()-self.command_at>.3
        response.success=self.gate.reset(self.clear,self.fresh(),stationary,self.endpoints())
        if response.success:
            self.command=Twist(); self.command_at=0.
        response.message='Stop released; issue a new motion command' if response.success else 'Need fresh clear scan and no active motion command'
        return response
    def tick(self):
        now=time.monotonic()
        if self.pending:
            scan,arrival=self.pending
            try:
                age=(self.get_clock().now().nanoseconds-(scan.header.stamp.sec*1000000000+scan.header.stamp.nanosec))*1e-9
                if age<-.1 or age>.5: raise RuntimeError('stale_scan_timestamp')
                tf=self.buffer.lookup_transform('base_link',scan.header.frame_id,rclpy.time.Time.from_msg(scan.header.stamp))
                p=planar_pose(tf.transform)
                args=(scan.ranges,scan.angle_min,scan.angle_increment,scan.range_min,scan.range_max,p)
                self.clear,self.reason,self.nearest=front_clear(*args)
                self.points=scan_points(*args); self.healthy=scan_healthy(*args)
                self.live=LiveScan(*args)
                if not self.healthy:self.clear=False;self.reason='insufficient_scan'
                self.scan_at=arrival; self.pending=None
            except (TransformException,RuntimeError):
                self.clear=False; self.reason='scan_or_transform_unavailable'
                self.healthy=False
                if now-arrival>.5: self.pending=None
        w=max(-.3,min(.3,self.command.angular.z))
        v=guarded_linear(self.command.linear.x,w,self.live)
        motion_ok,motion_reason=motion_clear(self.points,v,w)
        allowed,reason=self.gate.decide(motion_ok,self.fresh(),now-self.command_at<.3,self.endpoints(),self.moving(),
                                       scan_valid=self.healthy,now=now)
        output=Twist()
        if allowed:
            output.linear.x=v
            output.angular.z=w
        self.output.publish(output)
        msg=String(); msg.data=json.dumps({'allowed':allowed,'latched':self.gate.latched,'reason':reason,'scan_reason':self.reason,'motion_reason':motion_reason,'nearest_front_x_m':self.nearest,'scan_age_s':now-self.scan_at,'output_linear':output.linear.x,'output_angular':output.angular.z,'front_limit_m':GEOMETRY.front_limit,'other_limit_m':GEOMETRY.other_limit,'turn_radius_m':GEOMETRY.turn_radius,'geometry':GEOMETRY.shape,'policy_version':POLICY_VERSION,'max_linear_speed_mps':MAX_LINEAR_SPEED,'avoid_distance_m':AVOID_DISTANCE})
        self.status.publish(msg)

def main():
    rclpy.init(); n=FrontStop()
    try: rclpy.spin(n)
    except (KeyboardInterrupt,ExternalShutdownException): pass
    except Exception:
        if rclpy.ok(): raise
    finally:
        if rclpy.ok(): n.output.publish(Twist())
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
if __name__=='__main__': main()
