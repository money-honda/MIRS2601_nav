"""Visual approach with unchanged map/odom/LiDAR/policy-7 independent stop gates."""
import argparse
import json
import math
from pathlib import Path
import sys
import time
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger
from pin_navigation import PinNavigation,TransformPending
from person_approach.person_target import CameraTarget,Configuration
from camera_navigation import CappedPublisher
from visual_range import VisualTarget
from camera_distance import measure
from tf2_ros import TransformException
from pin_navigation import planar_pose


class VisualNavigation(PinNavigation):
    def __init__(self,config,reference_distance=1.5):
        super().__init__();self.config=config;self.reference_distance=reference_distance
        self.target=None;self.sequences={};self.visual=None;self.armed=False;self.enabled=False
        self.deadline=None;self.acquiring_at=None;self.reference_pose=None;self.requested=(0.,0.)
        self.estimate=None;self.guard_reason=None
        self.body_box=None;self.lidar_range=None;self.lidar_stamp=None;self.reference_lidar=[];self.range_details=None
        self.status_pub=self.create_publisher(String,'/camera_approach/status',10)
        self.create_subscription(String,'/person_target',self.on_target,1)
        self.create_service(Trigger,'/camera_approach/preview',self.on_preview)
        self.create_service(Trigger,'/camera_approach/start',self.on_start)
        self.create_service(Trigger,'/camera_approach/stop',self.on_stop)

    def destroy_publisher(self,publisher):
        return super().destroy_publisher(publisher.raw if isinstance(publisher,CappedPublisher) else publisher)

    def on_target(self,message):
        try:
            if len(message.data)>8192:raise ValueError('Oversized target packet')
            data=json.loads(message.data);target=CameraTarget.parse(data)
            if target.seq<=self.sequences.get(target.source,-1):return
            if len(self.sequences)>8:self.sequences.clear()
            self.sequences[target.source]=target.seq;self.target=target;self.body_box=data.get('body_bbox_xyxy')
        except (ValueError,TypeError,KeyError) as error:
            self.target=None
            if self.armed:self.finish('error',str(error))

    def validate_target(self):
        if not self.armed or self.target is None or self.visual is None:raise ValueError('No armed selected person')
        self.visual.check(self.target,self.get_clock().now().nanoseconds*1e-9)
        if self.count_publishers('/person_target')!=1:raise ValueError('One camera source is required')
        if self.enabled and (self.lidar_stamp is None or self.get_clock().now().nanoseconds*1e-9-self.lidar_stamp>.5):
            raise ValueError('距離データが古いため停止しました')

    def on_preview(self,request,response):
        try:
            if self.armed or self.publisher is not None:raise ValueError('Stop the previous approach first')
            if self.count_publishers('/cmd_vel')!=0:raise ValueError('Another motion command is active')
            if self.target is None:raise ValueError('Select a currently visible person first')
            self.visual=VisualTarget(self.config,self.reference_distance)
            self.visual.check(self.target,self.get_clock().now().nanoseconds*1e-9)
            pose=self.ready()
            self.reference_pose=(pose['x'],pose['y'],pose['a']);self.acquiring_at=time.monotonic()
            self.armed=True;self.enabled=False;self.estimate=None
            self.lidar_range=self.lidar_stamp=None;self.reference_lidar=[]
            self.state='measuring';self.message='既知の距離で顔の大きさを測定中・走行なし'
            response.success=True;response.message='Reference capture/preview only; no motion publisher'
        except (ValueError,TransformPending) as error:response.success=False;response.message=str(error)
        return response

    def on_start(self,request,response):
        try:
            if not self.armed or self.enabled or self.state!='preview':raise ValueError('Confirm the reference and clear path in preview first')
            self.validate_target();pose=self.ready()
            linear,angular,distance=self.guidance()
            if distance<=1.25:raise ValueError('Already within the stopping distance')
            allowed,reason=self.motion_allowed(linear,angular,pose)
            if not allowed:raise ValueError(reason)
            if self.count_publishers('/cmd_vel')!=0:raise ValueError('Another motion command is active')
            self.publisher=CappedPublisher(super().create_publisher(Twist,'/cmd_vel',10),.10,self.validate_target)
            self.finish_at=None;self.enabled=True;self.started=time.monotonic();self.deadline=self.started+30.
            self.previous_pose=pose;self.zero()
            response.success=True;response.message='Approach enabled: <=0.10 m/s, LiDAR stop 1.25 m, 30 s maximum'
        except (ValueError,TransformPending) as error:response.success=False;response.message=str(error)
        return response

    def on_stop(self,request,response):
        self.finish('cancelled','人物への接近を中止しました');response.success=True;response.message='Stopped';return response

    def finish(self,state,message):
        self.armed=self.enabled=False;self.requested=(0.,0.);self.deadline=None
        if self.publisher is not None:super().finish(state,message)
        else:self.state=state;self.message=message

    def lidar_distance(self,predicted):
        clock=self.get_clock().now().nanoseconds*1e-9;candidates=[]
        for scan,received in self.scan_queue:
            stamp=scan.header.stamp.sec+scan.header.stamp.nanosec*1e-9
            skew=abs(stamp-self.target.stamp)
            if time.monotonic()-received<=.5 and -.1<=clock-stamp<=.5 and skew<=.2:
                candidates.append((skew,stamp,scan))
        for skew,stamp,scan in sorted(candidates,key=lambda v:v[:2]):
            try:laser=planar_pose(self.buffer.lookup_transform('base_link',scan.header.frame_id,rclpy.time.Time.from_msg(scan.header.stamp)).transform)
            except TransformException:continue
            result=measure(scan.ranges,scan.angle_min,scan.angle_increment,scan.range_min,scan.range_max,
                           laser,self.config,self.body_box,predicted,self.lidar_range,
                           stamp-self.lidar_stamp if self.lidar_stamp is not None else 0.)
            self.lidar_range=result['distance_m'];self.lidar_stamp=stamp
            self.range_details=dict(result,scan_age_s=clock-stamp,camera_scan_skew_s=skew)
            return self.lidar_range
        raise TransformPending('人物の画像と同時刻の距離データを待っています')

    def guidance(self):
        now=self.get_clock().now().nanoseconds*1e-9
        width,error=self.visual.check(self.target,now)
        import statistics
        reference=statistics.median(self.reference_lidar)
        forward=self.config.camera_x_m-.005
        predicted=forward+(reference-forward)*self.visual.reference_width/width
        distance=self.lidar_distance(predicted);self.estimate=distance
        angular=max(-.20,min(.20,-.8*error))
        return (.10 if abs(error)<=.06 else 0.),angular,distance

    def visual_tick(self):
        now=time.monotonic()
        if not self.armed:
            if self.publisher is not None:
                self.zero()
                if self.finish_at is not None and now>=self.finish_at:
                    self.destroy_publisher(self.publisher);self.publisher=None;self.finish_at=None
            return
        self.validate_target()
        pose=self.ready()  # Same map, scan-time TF, SLAM, ESP, guard and unknown-space gates.
        if self.enabled and now>=self.deadline:raise ValueError('30秒の上限で停止しました')
        if self.visual.reference_width is None:
            if now-self.acquiring_at>10:raise ValueError('顔の大きさを安定して測定できません')
            if math.dist((pose['x'],pose['y']),self.reference_pose[:2])>.03 or abs(pose['a']-self.reference_pose[2])>.05:
                raise ValueError('基準を測定中に機体が動きました')
            distance=self.lidar_distance(self.reference_distance);self.reference_lidar.append(distance)
            if not self.visual.reference(self.target,self.get_clock().now().nanoseconds*1e-9):return
        linear,angular,self.estimate=self.guidance()
        if self.estimate<=1.25:self.finish('arrived','LiDARの停止距離約1.25mに達しました');return
        allowed,reason=self.motion_allowed(linear,angular,pose);self.guard_reason=reason
        self.requested=(linear,angular) if allowed else (0.,0.)
        self.state='approaching' if self.enabled else 'preview'
        self.message='人物へ低速で接近中' if self.enabled else '基準を確認しました・走行指令なし'
        if not allowed:self.state='waiting_obstacle';self.message=reason
        if not self.enabled:return
        if self.count_publishers('/cmd_vel')!=1 or self.publisher.get_subscription_count()!=1:
            self.zero();return
        if math.hypot(pose['x']-self.previous_pose['x'],pose['y']-self.previous_pose['y'])>.30 or abs(pose['a']-self.previous_pose['a'])>.30:
            raise ValueError('位置情報が急変したため停止しました')
        self.previous_pose=pose
        if now-self.started<1.:
            self.zero();return
        message=Twist();message.linear.x,message.angular.z=self.requested;self.publisher.publish(message)

    def tick(self):
        if not hasattr(self,'visual'):return
        try:self.visual_tick()
        except Exception as error:self.finish('error',str(error))
        output=self.publisher.last if self.publisher else (0.,0.)
        message=String();message.data=json.dumps(dict(state=self.state,message=self.message,armed=self.armed,
            motion_enabled=self.enabled,person_id=self.visual.person_id if self.visual else None,
            range_method='lidar_in_camera_selected_direction',distance_m=self.estimate,stop_distance_m=1.25,
            distance_details=self.range_details,
            approached_m=(__import__('statistics').median(self.reference_lidar)-self.estimate) if self.reference_lidar and self.estimate is not None else None,
            reference_distance_m=self.reference_distance,reference_width_px=self.visual.reference_width if self.visual else None,
            camera_age_s=self.get_clock().now().nanoseconds*1e-9-self.target.stamp if self.target else None,
            preview_linear_mps=self.requested[0],preview_angular_rps=self.requested[1],
            requested_linear_mps=output[0],requested_angular_rps=output[1],guard_reason=self.guard_reason,
            updated_at=time.time()),ensure_ascii=False,allow_nan=False);self.status_pub.publish(message)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--config',type=Path,default=Path(__file__).with_name('config.json'))
    parser.add_argument('--reference-distance',type=float,default=1.5);args=parser.parse_args()
    rclpy.init(args=['--ros-args','-r','__node:=camera_visual_approach']);node=VisualNavigation(Configuration.load(args.config),args.reference_distance)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if rclpy.ok():node.zero()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
