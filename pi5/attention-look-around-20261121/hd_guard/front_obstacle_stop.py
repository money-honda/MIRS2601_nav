"""HD bench stand-in for the body guard (runtime tools/front_obstacle_stop.py): a plain relay, no stop of any kind
(user, 2026-12-09: all safety removed in HD, to be re-implemented). /cmd_vel goes to /cmd_vel_safe at 20 Hz
(angular clamped to the motion limit); zero only when no /cmd_vel sender is left or the command is not a number.
The status keeps the original's settings fields, which the navigation status and `make up` read. Same file name,
so it counts as the running guard. Start: make hd-guard. Wheels lifted only."""
import sys
sys.path.insert(0,'/home/mirs2601/mirs260x_migration/tools')  # runtime modules and settings, as the original guard
import json,math,time
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger
from robot_geometry import GEOMETRY,GEOMETRY_SETTINGS_ID,geometry_settings_current
from encoder_runtime import USE_ENCODERS,MOTOR_CONTROL
from navigation_policy import (POLICY_VERSION,MIN_LINEAR_SPEED,MAX_LINEAR_SPEED,MAX_ANGULAR_SPEED,AVOID_DISTANCE,
                               MIN_TURN_ANGULAR_SPEED,TURN_IN_PLACE_THRESHOLD_RAD,HEADING_TOLERANCE_RAD,
                               REVERSE_ENABLED,OBSTACLE_STOP_ENABLED,MOTION_SETTINGS_ID)

class Relay(Node):
    def __init__(self):
        super().__init__('front_obstacle_stop')
        self.command=Twist()
        self.output=self.create_publisher(Twist,'/cmd_vel_safe',10)
        self.status=self.create_publisher(String,'/front_stop/status',10)
        self.create_subscription(Twist,'/cmd_vel',self.on_command,10)
        self.create_service(Trigger,'/front_stop/reset',self.reset)  # make release: nothing latches
        self.create_timer(.05,self.tick)
    def on_command(self,msg): self.command=msg
    def reset(self,request,response):
        response.success=True;response.message='HD relay: nothing to release'
        return response
    def tick(self):
        output=Twist();c=self.command
        if self.count_publishers('/cmd_vel')>0 and all(math.isfinite(x) for x in (c.linear.x,c.angular.z)):
            output.linear.x=c.linear.x
            output.angular.z=max(-MAX_ANGULAR_SPEED,min(MAX_ANGULAR_SPEED,c.angular.z))
        self.output.publish(output)
        msg=String();msg.data=json.dumps({'hd_relay':True,'allowed':True,'latched':False,'reason':'hd_relay','scan_reason':'not_checked','motion_reason':'not_checked','scan_age_s':0.,'output_linear':output.linear.x,'output_angular':output.angular.z,'front_limit_m':GEOMETRY.front_limit,'rear_limit_m':GEOMETRY.rear_limit,'other_limit_m':GEOMETRY.other_limit,'turn_radius_m':GEOMETRY.turn_radius,'geometry':GEOMETRY.shape,'robot_radius_m':GEOMETRY.cylinder_radius,'geometry_settings_id':GEOMETRY_SETTINGS_ID,'geometry_settings_current':geometry_settings_current(),'policy_version':POLICY_VERSION,'obstacle_stop_enabled':OBSTACLE_STOP_ENABLED,'motion_settings_id':MOTION_SETTINGS_ID,'encoder_enabled':USE_ENCODERS,'motor_control':MOTOR_CONTROL,'reverse_enabled':REVERSE_ENABLED,'reverse_limit_m':.5 if REVERSE_ENABLED else 0.,'min_linear_speed_mps':MIN_LINEAR_SPEED,'max_linear_speed_mps':MAX_LINEAR_SPEED,'max_angular_speed_rad_s':MAX_ANGULAR_SPEED,'min_turn_angular_speed_rad_s':MIN_TURN_ANGULAR_SPEED,'turn_in_place_threshold_rad':TURN_IN_PLACE_THRESHOLD_RAD,'heading_tolerance_rad':HEADING_TOLERANCE_RAD,'avoid_distance_m':AVOID_DISTANCE,'updated_at':time.time()})
        self.status.publish(msg)

def main():
    rclpy.init(); n=Relay()
    try: rclpy.spin(n)
    except (KeyboardInterrupt,ExternalShutdownException): pass
    finally:
        if rclpy.ok(): n.output.publish(Twist())
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
if __name__=='__main__': main()
