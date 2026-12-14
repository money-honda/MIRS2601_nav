"""Local camera/LiDAR approach. Map navigation remains a separate, exclusive mode.

Default is preview-only: no motion publisher can be created. Motion additionally
requires --enable-motion, a stable preview, then an explicit start service.
"""
import argparse,json,math,statistics,sys,time
from collections import deque
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String,Float64MultiArray
from std_srvs.srv import Trigger
from tf2_ros import Buffer,TransformListener,TransformException
from scan_projection import planar_pose
from scan_pairing import RawScanCache,RawScanPending
from self_filter_model import active_model
from live_scan_safety import LiveScan
from robot_geometry import require_geometry_match
from encoder_runtime import USE_ENCODERS
from navigation_policy import POLICY_VERSION,MOTION_SETTINGS_ID,OBSTACLE_STOP_ENABLED,MAX_LINEAR_SPEED,MAX_ANGULAR_SPEED
from person_approach.person_target import CameraTarget,Configuration
from camera_distance import measure
from visual_range import VisualTarget
from local_approach_settings import ApproachSettings,TurnPulse
from one_look_track import SurfaceTrack
from camera_identity_approach.recognition_settings import SETTINGS as RECOGNITION

class WaitingForScan(Exception):pass

class CameraLidarApproach(Node):
    def __init__(self,config,settings=None,enable_motion=False):
        super().__init__('camera_lidar_approach')
        self.config=config;self.settings=settings or ApproachSettings();self.enable_motion=enable_motion
        if self.settings.linear_mps>MAX_LINEAR_SPEED or self.settings.angular_rps>MAX_ANGULAR_SPEED:
            raise ValueError('Approach limits exceed the shared motion settings')
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.raw_scans=RawScanCache();self.scans=deque(maxlen=12);self.target=None;self.body_box=None;self.sequences={}
        self.guard=None;self.guard_at=0.;self.diag_at=0.;self.mode=None
        self.live=None;self.visual=None;self.reference_ranges=[];self.lidar_range=None;self.lidar_stamp=None
        self.observer_heartbeat_at=None;self.progress_at=None;self.progress_range=None;self.one_look=None;self.range_details=None;self.publisher=None;self.release_at=None;self.armed=False;self.motion_active=False
        self.acquiring_at=None;self.started=None;self.state='idle';self.message='人物を選んで距離確認を開始してください'
        self.requested=(0.,0.);self.output=(0.,0.);self.turn=TurnPulse(self.settings)
        self.create_subscription(LaserScan,'/scan',lambda m:self.scans.append((m,time.monotonic())),qos_profile_sensor_data)
        self.create_subscription(LaserScan,'/scan_raw',self.raw_scans.add,qos_profile_sensor_data)
        self.create_subscription(String,'/person_target',self.on_target,1)
        self.create_subscription(String,'/front_stop/status',self.on_guard,10)
        self.create_subscription(Float64MultiArray,'/rc_debug',self.on_diag,10)
        self.status=self.create_publisher(String,'/camera_approach/status',10)
        for action,callback in [('preview',self.preview),('start',self.start),('stop',self.stop),('heartbeat',self.heartbeat)]:
            self.create_service(Trigger,'/camera_approach/'+action,callback)
        self.create_timer(.05,self.tick)
    def on_guard(self,m):
        try:self.guard=json.loads(m.data);self.guard_at=time.monotonic()
        except ValueError:pass
    def on_diag(self,m):
        if len(m.data)>=13:self.mode=m.data[12];self.diag_at=time.monotonic()
    def on_target(self,m):
        try:
            if len(m.data)>8192:raise ValueError('Oversized person packet')
            data=json.loads(m.data);target=CameraTarget.parse(data)
            if target.seq<=self.sequences.get(target.source,-1):return
            if len(self.sequences)>8:self.sequences.clear()
            self.sequences[target.source]=target.seq;self.target=target;self.body_box=data.get('body_bbox_xyxy')
            if self.armed and self.one_look is not None:self.one_look.context(target.source,target.person_id)
        except (ValueError,TypeError,KeyError) as e:
            self.target=None
            if self.armed:self.finish('error',str(e))
    def clock(self):return self.get_clock().now().nanoseconds*1e-9
    def person(self):
        if self.count_publishers('/person_target')!=1:raise ValueError('人物情報の配信元を確認できません')
        if self.one_look is not None:
            if self.target is None:raise ValueError('No selected target')
            self.one_look.context(self.target.source,self.target.person_id)
            return 0.,self.one_look.image_error(self.config)
        if self.target is None or self.visual is None:raise ValueError('選択した人物の情報がありません')
        result=self.visual.check(self.target,self.clock())
        if self.count_publishers('/person_target')!=1:raise ValueError('人物情報の配信元を確認できません')
        return result
    def sensors_ready(self):
        now=time.monotonic();g=self.guard
        if not g or now-self.guard_at>.5:raise ValueError('停止処理の応答がありません')
        if self.count_publishers('/front_stop/status')!=1:raise ValueError('停止処理の配信元が重複しています')
        require_geometry_match(g)
        if g.get('policy_version')!=POLICY_VERSION or g.get('motion_settings_id')!=MOTION_SETTINGS_ID:
            raise ValueError('停止処理と接近機能の設定が一致しません')
        if g.get('latched'):raise ValueError('異常停止が保持されています。原因を確認してください')
        if not math.isfinite(g.get('scan_age_s',math.inf)) or g.get('scan_age_s',math.inf)>.5 or g.get('scan_reason') not in ('clear','front_obstacle'):
            raise ValueError('LiDARのスキャンを確認できません')
        if now-self.diag_at>.5 or self.mode!=(1. if USE_ENCODERS else 0.):raise ValueError('ESP32の通信・設定を確認できません')
        if self.count_publishers('/cmd_vel_safe')!=1 or self.count_subscribers('/cmd_vel_safe')<1:
            raise ValueError('停止処理からESP32への接続を確認できません')
        expected=1 if self.publisher is not None else 0
        if self.count_publishers('/cmd_vel')!=expected:raise ValueError('別の走行指令があります')
        if self.count_publishers('/scan')!=1:raise ValueError('スキャンの配信元を確認できません')
        if active_model() is not None and self.count_publishers('/scan_raw')!=1:raise ValueError('元のスキャンの配信元を確認できません')
    def verified_scan(self,scan):
        tf=self.buffer.lookup_transform('base_link',scan.header.frame_id,rclpy.time.Time.from_msg(scan.header.stamp))
        laser=planar_pose(tf.transform)
        source=self.raw_scans.ranges_for(scan) if active_model() is not None else None
        live=LiveScan(scan.ranges,scan.angle_min,scan.angle_increment,scan.range_min,scan.range_max,laser,source_ranges=source)
        if not live.healthy:raise ValueError('LiDARの全周データが不足しています')
        return live,laser
    def distance(self,predicted):
        clock=self.clock();choices=[]
        for scan,received in self.scans:
            at=scan.header.stamp.sec+scan.header.stamp.nanosec*1e-9;skew=abs(at-self.target.stamp)
            if time.monotonic()-received<=.5 and -.1<=clock-at<=.5 and skew<=.2:choices.append((skew,at,scan))
        for skew,at,scan in sorted(choices,key=lambda x:x[:2]):
            try:live,laser=self.verified_scan(scan)
            except (TransformException,RawScanPending):continue
            # Only small changes from the measured surface are accepted. If it
            # disappears, a deeper background surface cannot replace it.
            result=measure(scan.ranges,scan.angle_min,scan.angle_increment,scan.range_min,scan.range_max,
                           laser,self.config,self.body_box,predicted,self.lidar_range,
                           at-self.lidar_stamp if self.lidar_stamp is not None else 0.)
            if self.lidar_range is not None:
                dt=max(0.,min(.5,at-self.lidar_stamp))
                if abs(result['distance_m']-self.lidar_range)>.06+.5*dt:
                    raise ValueError('人物方向の距離が急変したため停止しました')
            self.live=live;self.lidar_range=result['distance_m'];self.lidar_stamp=at
            self.range_details=dict(result,scan_age_s=clock-at,camera_scan_skew_s=skew)
            return self.lidar_range
        raise WaitingForScan('画像と同時刻のLiDARデータを待っています')
    def preview(self,request,response):
        try:
            if self.armed or self.publisher is not None:raise ValueError('先に接近を停止してください')
            self.one_look=None
            if self.target is None:raise ValueError('A fresh identified face is required once')
            self.target.valid(self.clock(),self.config)
            if abs(self.target.yaw-self.config.neutral_head_yaw_deg)>RECOGNITION.approach_yaw_deg or abs(self.target.pitch-self.config.neutral_head_pitch_deg)>RECOGNITION.approach_pitch_deg:
                raise ValueError('Look toward the robot once to start')
            self.sensors_ready()
            self.lidar_range=self.lidar_stamp=None;self.range_details=None
            distance=self.distance(self.settings.reference_distance_m)
            u=self.target.bbox[0]+self.target.bbox[2]/2
            ray=math.atan2(self.config.cx_px-u,self.config.fx_px)+math.radians(self.config.camera_yaw_deg)
            cx,cy=self.config.camera_x_m,self.config.camera_y_m
            dot=cx*math.cos(ray)+cy*math.sin(ray)
            length=-dot+math.sqrt(dot*dot+distance*distance-cx*cx-cy*cy)
            bearing=math.atan2(cy+length*math.sin(ray),cx+length*math.cos(ray))
            track=SurfaceTrack(self.target.source,self.target.person_id,self.lidar_stamp,distance,bearing)
            track.update(self.live.points,self.lidar_stamp,self.clock())
            self.one_look=track;self.visual=None
            self.armed=True;self.acquiring_at=time.monotonic();self.state='measuring'
            self.message='一度の顔確認後、LiDARで対象を確認中・走行なし'
            response.success=True;response.message='One-look target acquired; preview only'
        except Exception as e:response.success=False;response.message=str(e)
        return response
    def heartbeat(self,request,response):
        response.success=bool(self.motion_active)
        response.message='Alive' if self.motion_active else 'Approach is not running'
        if self.motion_active:self.observer_heartbeat_at=time.monotonic()
        return response
    def control_one_look(self):
        self.sensors_ready();self.person();now=self.clock()
        if self.motion_active and self.settings.max_duration_s is None and (self.observer_heartbeat_at is None or time.monotonic()-self.observer_heartbeat_at>1.5):
            raise ValueError('実行コマンドとの接続が途切れたため停止しました')
        if self.motion_active and self.settings.max_duration_s is not None and time.monotonic()-self.started>=self.settings.max_duration_s:
            self.finish('timeout',f'{self.settings.max_duration_s:g}秒の上限で停止しました');return
        if not self.motion_active and now-self.one_look.created>5.:
            raise ValueError('Initial look expired; confirm the target again')
        for scan,received in reversed(self.scans):
            stamp=scan.header.stamp.sec+scan.header.stamp.nanosec*1e-9
            if time.monotonic()-received>.5 or not -.1<=now-stamp<=.5:continue
            if self.one_look.last_stamp is not None and stamp<self.one_look.last_stamp:continue
            try:live,laser=self.verified_scan(scan)
            except (TransformException,RawScanPending) as e:
                self.get_logger().warning(f'GAPLOG scan skipped stamp={stamp:.3f} {type(e).__name__}');continue
            last=self.one_look.last_stamp
            if last is not None and stamp-last>.3:self.get_logger().warning(f'GAPLOG update gap {stamp-last:.3f}s now-stamp={now-stamp:.3f}')
            detail=self.one_look.update(live.points,stamp,now,*self.output)
            self.live=live;self.lidar_stamp=stamp;self.lidar_range=detail['distance_m'];self.range_details=detail
            break
        else:raise ValueError('Fresh verified LiDAR tracking data unavailable')
        if self.lidar_range<=self.settings.stop_distance_m:
            self.finish('arrived' if self.motion_active else 'at_standoff','LiDARの停止距離に達しました');return
        if self.motion_active:
            if self.progress_range is None or self.lidar_range<=self.progress_range-.03:
                self.progress_range=self.lidar_range;self.progress_at=time.monotonic()
            elif time.monotonic()-self.progress_at>8.:
                raise ValueError('8秒間接近が進まないため停止しました')
        if self.one_look.frames<3:
            self.zero();return
        error=self.one_look.image_error(self.config)
        linear,angular=self.turn.command(error,self.lidar_stamp,now)
        if OBSTACLE_STOP_ENABLED:
            allowed,reason=self.live.allows(linear,angular)
            if not allowed:self.zero();self.state='waiting_obstacle';self.message=reason;return
        self.requested=(linear,angular);self.state='approaching' if self.motion_active else 'preview'
        self.message='顔の初回確認後、LiDARで対象を追跡中'
        if not self.motion_active:return
        if self.publisher.get_subscription_count()!=1 or time.monotonic()-self.started<.3:self.zero();return
        self.person()
        if self.clock()-self.lidar_stamp>.5:raise ValueError('LiDAR tracking is stale')
        msg=Twist();msg.linear.x=linear;msg.angular.z=angular;self.publisher.publish(msg);self.output=(linear,angular)
    def start(self,request,response):
        try:
            if not self.enable_motion:raise ValueError('確認専用モードです。走行は有効になっていません')
            if not self.armed or self.state!='preview' or self.publisher is not None:raise ValueError('先に安定した距離を確認してください')
            self.person();self.sensors_ready()
            if self.one_look is not None and self.clock()-self.one_look.created>5.:raise ValueError('Initial look expired')
            if self.lidar_stamp is None or self.clock()-self.lidar_stamp>.5:raise ValueError('最新の人物距離を確認してください')  # .3 before H4
            if self.lidar_range<=self.settings.stop_distance_m:raise ValueError('すでに停止距離の内側です')
            self.publisher=self.create_publisher(Twist,'/cmd_vel',10);self.motion_active=True
            self.started=time.monotonic();self.observer_heartbeat_at=self.started;self.progress_at=self.started;self.progress_range=self.lidar_range;self.turn=TurnPulse(self.settings);self.zero()
            response.success=True;response.message=f'Approach enabled, <= {self.settings.linear_mps:g} m/s; '+(f'until {self.settings.stop_distance_m:g} m' if self.settings.max_duration_s is None else f'<= {self.settings.max_duration_s:g} s')
        except Exception as e:response.success=False;response.message=str(e)
        return response
    def zero(self):
        self.output=(0.,0.)
        if self.publisher is not None:self.publisher.publish(Twist())
    def finish(self,state,message):
        self.zero();self.armed=False;self.motion_active=False;self.requested=(0.,0.);self.state=state;self.message=message
        if self.publisher is not None:self.release_at=time.monotonic()+.5
    def stop(self,request,response):
        self.finish('cancelled','人物への接近を停止しました');response.success=True;response.message='Stopped';return response
    def control(self):
        if not self.armed:
            self.zero()
            if self.publisher is not None and self.release_at is not None and time.monotonic()>=self.release_at:
                self.destroy_publisher(self.publisher);self.publisher=None;self.release_at=None
            return
        if self.one_look is not None:self.control_one_look();return
        self.sensors_ready();width,error=self.person()
        if self.motion_active and self.settings.max_duration_s is not None and time.monotonic()-self.started>=self.settings.max_duration_s:
            self.finish('timeout',f'{self.settings.max_duration_s:g}秒の上限で停止しました');return
        if self.visual.reference_width is None:
            if time.monotonic()-self.acquiring_at>10:raise ValueError('基準の距離を安定して確認できません')
            distance=self.distance(self.settings.reference_distance_m)
            if self.visual.last_seq!=self.target.seq:self.reference_ranges.append(distance)
            if self.reference_ranges and max(self.reference_ranges)-min(self.reference_ranges)>.06:
                raise ValueError('基準の測定中に距離が変化しました')
            if not self.visual.reference(self.target,self.clock()):return
        offset=self.config.camera_x_m-.005
        predicted=offset+(statistics.median(self.reference_ranges)-offset)*self.visual.reference_width/width
        distance=self.distance(predicted)
        if distance<=self.settings.stop_distance_m:
            self.finish('arrived' if self.motion_active else 'at_standoff','LiDARの停止距離に達しました');return
        linear,angular=self.turn.command(error,self.target.stamp,self.clock())
        if OBSTACLE_STOP_ENABLED:
            allowed,reason=self.live.allows(linear,angular)
            if not allowed:self.requested=(0.,0.);self.zero();self.state='waiting_obstacle';self.message=reason;return
        self.requested=(linear,angular);self.state='approaching' if self.motion_active else 'preview'
        self.message='人物へ接近中' if self.motion_active else '人物と距離を確認しました・走行なし'
        if not self.motion_active:return
        if self.publisher.get_subscription_count()!=1:self.zero();return
        if time.monotonic()-self.started<.3:self.zero();return
        self.person()  # Recheck the exposure timestamp immediately before output.
        if self.clock()-self.lidar_stamp>.5:raise ValueError('人物の距離データが古くなりました')
        msg=Twist();msg.linear.x=linear;msg.angular.z=angular;self.publisher.publish(msg);self.output=(linear,angular)
    def tick(self):
        t0=time.monotonic();prev=getattr(self,'_tick_t0',None);self._tick_t0=t0
        if prev is not None and t0-prev>.2:self.get_logger().warning(f'GAPLOG tick delayed {t0-prev:.3f}s (period .05)')
        try:self.control()
        except WaitingForScan:
            self.zero();self.requested=(0.,0.)
            if self.lidar_stamp is None:
                if self.acquiring_at is None or time.monotonic()-self.acquiring_at>.5:
                    self.finish('error','同時刻の距離データが届かないため停止しました')
            elif self.clock()-self.lidar_stamp>.5:self.finish('error','同時刻の距離データが届かないため停止しました')
        except Exception as e:self.finish('error',str(e))
        msg=String();msg.data=json.dumps(dict(state=self.state,message=self.message,armed=self.armed,
            motion_enabled=self.motion_active,motion_capable=self.enable_motion,map_required=False,
            person_id=self.one_look.person_id if self.one_look else self.visual.person_id if self.visual else None,distance_m=self.lidar_range,
            one_look=self.one_look.status(self.clock()) if self.one_look else None,
            stop_distance_m=self.settings.stop_distance_m,range_method='lidar_in_camera_selected_direction',
            distance_details=self.range_details,camera_age_s=self.clock()-self.target.stamp if self.target else None,
            preview_linear_mps=self.requested[0],preview_angular_rps=self.requested[1],requested_linear_mps=self.output[0],
            requested_angular_rps=self.output[1],max_duration_s=self.settings.max_duration_s,
            max_linear_mps=self.settings.linear_mps,max_angular_rps=self.settings.angular_rps,
            obstacle_stop_enabled=OBSTACLE_STOP_ENABLED,scan_health_source=getattr(self.live,'health_source',None),updated_at=time.time()),
            ensure_ascii=False,allow_nan=False);self.status.publish(msg)

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--enable-motion',action='store_true')
    parser.add_argument('--config',type=Path,default=Path(__file__).with_name('config.json'))
    args=parser.parse_args();rclpy.init();node=CameraLidarApproach(Configuration.load(args.config),enable_motion=args.enable_motion)
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        if rclpy.ok():node.zero()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
