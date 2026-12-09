"""HD bench copy of the body guard (runtime tools/front_obstacle_stop.py, 2026-12-09): nothing stops.
Every reason the original would stop for is printed as [ガード停止(無視)] and the /cmd_vel command passes through
to /cmd_vel_safe unchanged (angular clamp kept). Only when no /cmd_vel sender is left, or the command is not a
number, the output is zero. Same file name, so `make up` counts it as the running guard. Start: make hd-guard.
Never for floor runs."""
import sys
sys.path.insert(0,'/home/mirs2601/mirs260x_migration/tools')  # runtime modules and settings, as the original guard
import time,json,math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy,ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import String,Float64MultiArray
from std_srvs.srv import Trigger
from tf2_ros import Buffer,TransformListener,TransformException
from scan_projection import planar_pose
from front_obstacle_logic import front_clear,StopGate,scan_points,scan_healthy
from robot_geometry import motion_clear,GEOMETRY,GEOMETRY_SETTINGS_ID,geometry_settings_current
from encoder_runtime import USE_ENCODERS,MOTOR_CONTROL
from live_scan_safety import LiveScan,guard_map_free,swept_protection_known_free
from functools import lru_cache
from scan_pairing import RawScanCache,RawScanPending
from self_filter_model import active_model
from navigation_policy import (POLICY_VERSION,MIN_LINEAR_SPEED,MAX_LINEAR_SPEED,MAX_ANGULAR_SPEED,AVOID_DISTANCE,
                               MIN_TURN_ANGULAR_SPEED,TURN_IN_PLACE_THRESHOLD_RAD,HEADING_TOLERANCE_RAD,
                               REVERSE_ENABLED,guarded_linear,OBSTACLE_STOP_ENABLED,MOTION_SETTINGS_ID)

class FrontStop(Node):
    def __init__(self):
        super().__init__('front_obstacle_stop')
        self.buffer=Buffer(); self.listener=TransformListener(self.buffer,self)
        self.command=Twist(); self.command_at=0.; self.scan_at=0.; self.clear=False
        self.reason='no_scan'; self.nearest=None; self.gate=StopGate(); self.pending=None
        self.points=[]; self.healthy=False; self.live=None; self.ignored=None
        self.raw_scans=RawScanCache()
        self.firmware_mode_ok=False;self.firmware_mode_at=0.
        self.map=None;self.map_at=0.;self.scan_stamp=None;self.map_pose_key=None;self.map_pose=None
        self.output=self.create_publisher(Twist,'/cmd_vel_safe',10)
        self.status=self.create_publisher(String,'/front_stop/status',10)
        self.create_subscription(Twist,'/cmd_vel',self.on_command,10)
        self.create_subscription(Float64MultiArray,'/rc_debug',self.on_firmware_mode,10)
        self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        self.create_subscription(LaserScan,'/scan_raw',self.raw_scans.add,qos_profile_sensor_data)
        q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid,'/map_dynamic',self.on_map,q)
        self.create_service(Trigger,'/front_stop/reset',self.reset)
        self.create_timer(.05,self.tick)
    def on_firmware_mode(self,msg):
        self.firmware_mode_ok=(len(msg.data)>=13 and msg.data[12]==(1. if USE_ENCODERS else 0.))
        self.firmware_mode_at=time.monotonic()
    def moving(self):
        c=self.command
        return abs(c.linear.x)>1e-6 or abs(c.angular.z)>1e-6
    def endpoints(self): return self.count_publishers('/cmd_vel')<=1 and self.count_publishers('/cmd_vel_safe')==1
    def fresh(self): return time.monotonic()-self.scan_at<.5
    def on_command(self,msg): self.command=msg; self.command_at=time.monotonic()
    def on_scan(self,msg): self.pending=(msg,time.monotonic())
    def on_map(self,msg):
        if len(msg.data)!=msg.info.width*msg.info.height:return
        self.map=msg;self.map_values=np.asarray(msg.data).reshape(msg.info.height,msg.info.width);self.map_at=time.monotonic()
    def known_free(self,x,y):
        if getattr(self,'map',None) is None or time.monotonic()-self.map_at>5 or self.scan_stamp is None:return False
        m=self.map.info
        if m.resolution<=0 or abs(m.origin.orientation.z)>1e-6 or abs(m.origin.orientation.w-1)>1e-6:return False
        key=(self.scan_stamp.sec,self.scan_stamp.nanosec)
        try:
            if key!=self.map_pose_key:
                tf=self.buffer.lookup_transform('map','base_link',rclpy.time.Time.from_msg(self.scan_stamp))
                self.map_pose=planar_pose(tf.transform);self.map_pose_key=key
        except TransformException:return False
        return guard_map_free(m,self.map_values,self.map_pose,x,y)
    def reset(self,request,response):
        stationary=not self.moving() or time.monotonic()-self.command_at>.3
        response.success=self.gate.reset(self.healthy and (self.clear or not OBSTACLE_STOP_ENABLED),self.fresh(),stationary,self.endpoints())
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
                source_ranges=None
                if active_model() is not None:
                    if self.count_publishers('/scan_raw')!=1:raise RuntimeError('raw_scan_source_count')
                    source_ranges=self.raw_scans.ranges_for(scan)
                args=(scan.ranges,scan.angle_min,scan.angle_increment,scan.range_min,scan.range_max,p)
                self.live=LiveScan(*args,source_ranges=source_ranges)
                self.clear,self.reason,self.nearest=front_clear(*args,health_ranges=self.live.health_ranges)
                self.points=self.live.points
                self.healthy=self.live.healthy
                self.scan_stamp=scan.header.stamp
                if not self.healthy:self.clear=False;self.reason='insufficient_scan'
                self.scan_at=arrival; self.pending=None
            except RawScanPending:
                # Retain the last verified scan only within the existing .5s
                # freshness budget while the matching source is in flight.
                if now-arrival>.5:
                    self.clear=False;self.healthy=False;self.reason='raw_scan_pair_unavailable';self.pending=None
            except (TransformException,RuntimeError,ValueError):
                self.clear=False; self.reason='scan_or_transform_unavailable'
                self.healthy=False
                if now-arrival>.5: self.pending=None
        w=max(-MAX_ANGULAR_SPEED,min(MAX_ANGULAR_SPEED,self.command.angular.z))
        v=guarded_linear(self.command.linear.x,w,self.live)
        motion_ok,motion_reason=motion_clear(self.points,v,w) if OBSTACLE_STOP_ENABLED else (True,'obstacle_stop_disabled')
        if OBSTACLE_STOP_ENABLED and motion_ok and abs(v)>1e-6:
            @lru_cache(maxsize=1)
            def post_gap_free():
                if self.scan_stamp is None or self.map is None or now-self.map_at>5:return False
                key=(self.scan_stamp.sec,self.scan_stamp.nanosec)
                if self.map_pose_key!=key or self.map_pose is None:return False
                return swept_protection_known_free(self.map.info,self.map_values,self.map_pose,v)
            motion_ok,motion_reason=self.live.direction_clear(v,known_free=self.known_free,post_gap_free=post_gap_free) if self.live else (False,'no_scan')
        if not OBSTACLE_STOP_ENABLED:
            # Only bypass object/directional clearance. Scan validity and age,
            # endpoint ownership, mode agreement and watchdogs still apply.
            motion_ok=True;motion_reason='obstacle_stop_disabled'
        # Reject the complete command, including its angular component. This
        # independent gate covers manual publishers as well as navigation.
        if not REVERSE_ENABLED and self.command.linear.x<0.:
            v=w=0.
            motion_ok=False;motion_reason='reverse_disabled'
        if not self.firmware_mode_ok or now-self.firmware_mode_at>.5:
            v=w=0.;motion_ok=False;motion_reason='firmware_mode_unconfirmed'
        if not all(math.isfinite(value) for value in (self.command.linear.x,self.command.angular.z)):
            v=w=0.;motion_ok=False;motion_reason='invalid_velocity_command'
        if not geometry_settings_current():
            v=w=0.;motion_ok=False;motion_reason='geometry_settings_reload_required'
        allowed,reason=self.gate.decide(motion_ok,self.fresh(),now-self.command_at<.3,self.endpoints(),self.moving(),
                                       scan_valid=self.healthy,now=now)
        self.gate.latched=False  # HD: nothing latches; the reason is printed and ignored
        ignored=None if allowed else f'{reason} (走行判定: {motion_reason}, スキャン: {self.reason})'
        if ignored!=getattr(self,'ignored',None):
            self.ignored=ignored
            if ignored:print(f'[ガード停止(無視)] {ignored}',flush=True)
        allowed,reason=True,'hd_no_stop'
        output=Twist()
        c=self.command
        if self.count_publishers('/cmd_vel')>0 and all(math.isfinite(x) for x in (c.linear.x,c.angular.z)):
            output.linear.x=c.linear.x
            output.angular.z=max(-MAX_ANGULAR_SPEED,min(MAX_ANGULAR_SPEED,c.angular.z))
        self.output.publish(output)
        msg=String(); msg.data=json.dumps({'hd_ignored':self.ignored,'allowed':allowed,'latched':self.gate.latched,'reason':reason,'scan_reason':self.reason,'motion_reason':motion_reason,'nearest_front_x_m':self.nearest,'scan_age_s':now-self.scan_at,'scan_health_source':getattr(self.live,'health_source',None),'filtered_scan_healthy':getattr(self.live,'filtered_healthy',False),'masked_return_count':getattr(self.live,'masked_return_count',0),'output_linear':output.linear.x,'output_angular':output.angular.z,'front_limit_m':GEOMETRY.front_limit,'rear_limit_m':GEOMETRY.rear_limit,'other_limit_m':GEOMETRY.other_limit,'turn_radius_m':GEOMETRY.turn_radius,'geometry':GEOMETRY.shape,'robot_radius_m':GEOMETRY.cylinder_radius,'geometry_settings_id':GEOMETRY_SETTINGS_ID,'geometry_settings_current':geometry_settings_current(),'policy_version':POLICY_VERSION,'obstacle_stop_enabled':OBSTACLE_STOP_ENABLED,'motion_settings_id':MOTION_SETTINGS_ID,'encoder_enabled':USE_ENCODERS,'motor_control':MOTOR_CONTROL,'reverse_enabled':REVERSE_ENABLED,'reverse_limit_m':.5 if REVERSE_ENABLED else 0.,'min_linear_speed_mps':MIN_LINEAR_SPEED,'max_linear_speed_mps':MAX_LINEAR_SPEED,'max_angular_speed_rad_s':MAX_ANGULAR_SPEED,'min_turn_angular_speed_rad_s':MIN_TURN_ANGULAR_SPEED,'turn_in_place_threshold_rad':TURN_IN_PLACE_THRESHOLD_RAD,'heading_tolerance_rad':HEADING_TOLERANCE_RAD,'avoid_distance_m':AVOID_DISTANCE})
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
