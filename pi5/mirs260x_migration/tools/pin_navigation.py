"""Local-only goal gateway and bounded map-feedback navigation through front stop."""
import copy,json,math,queue,secrets,threading,time
import numpy as np
from collections import deque
from pathlib import Path
from navigation_trace import NavigationTrace
from http.server import ThreadingHTTPServer,BaseHTTPRequestHandler
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy,qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist,PoseWithCovarianceStamped
from std_msgs.msg import String,Float64MultiArray
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer,TransformListener,TransformException
from rosidl_runtime_py.convert import message_to_ordereddict
from pin_nav_core import Grid,follow,wrap,avoidance_path,choose_direction,planning_bounds
from virtual_walls import WallStore
from live_scan_safety import LiveScan,guard_map_free,swept_protection_known_free
from functools import lru_cache
from scan_pairing import RawScanCache,RawScanPending
from self_filter_model import active_model
from robot_geometry import GEOMETRY,GEOMETRY_SETTINGS_ID,require_geometry_match
from encoder_runtime import USE_ENCODERS,MOTOR_CONTROL
from staged_turn import StagedTurn,bearing_error,turn_profile
from timed_rotation import TimedRotation
from stopped_mapping_settings import (STOPPED_ONLY_MAPPING,SETTINGS_ID as MAPPING_SETTINGS_ID,
    DRIVE_SEGMENT_SECONDS,STOP_SETTLE_SECONDS,STOP_ALIGNMENT_TIMEOUT_SECONDS)
from continuous_drive_settings import CONTINUOUS_LINEAR_DRIVE,SETTINGS_ID as DRIVE_SETTINGS_ID
from turn_settings import SETTINGS as TURN_SETTINGS,TURN_SETTINGS_ID
from distance_settings import forward_goal,arrival_tolerance_map,status as distance_settings_status
from scan_projection import planar_pose
from navigation_policy import (POLICY_VERSION,MAX_LINEAR_SPEED,MAX_ANGULAR_SPEED,AVOID_DISTANCE,
                               MIN_TURN_ANGULAR_SPEED,TURN_IN_PLACE_THRESHOLD_RAD,HEADING_TOLERANCE_RAD,
                               route_obstacle,speed_limit,ramp_speed,REVERSE_SPEED,REVERSE_DISTANCE,
                               MIN_LINEAR_SPEED,MAX_GOAL_DISTANCE,MAX_PATH_LENGTH,STALL_TIMEOUT,MAX_GOAL_TIME,REVERSE_ENABLED,OBSTACLE_STOP_ENABLED,MOTION_SETTINGS_ID)


class TransformPending(Exception):
    """A fresh scan is waiting for its matching transform; do not end the goal."""

class PinNavigation(Node):
    def __init__(self):
        super().__init__('pin_navigation')
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.map=None;self.map_at=0.;self.dirty=True;self.grid=None;self.grid_at=0.
        self.wall_store=WallStore(Path(__file__).with_name('virtual_walls.json'))
        self.guard=None;self.guard_at=0.;self.diag_at=0.;self.scan=None;self.scan_at=0.
        self.live=None;self.live_stamp=None;self.live_pose=None
        self.scan_queue=deque(maxlen=12);self.transform_wait_at=None
        self.raw_scans=RawScanCache()
        self.slam_pose_at=0.;self.slam_pose_stamp=None;self.pose_tf_age=None
        self.localized_pose=None
        self.firmware_encoder_mode=None
        self.pose=None;self.previous_pose=None;self.previous_at=0.
        self.publisher=None;self.finish_at=None;self.started=0.;self.heartbeat_at=0.
        self.run_id=None;self.lease=None;self.seq=-1;self.index=1;self.path=[];self.goal=None;self.plan=None
        self.wait_at=None;self.progress_at=0.;self.progress_pose=None
        self.state='idle';self.message='地図上で目的地を選んでください';self.distance=None
        self.distance_scale=1.;self.distance_mode='map';self.requested_distance=None
        self.turn=StagedTurn();self.turn_target=None;self.turn_anchor=None;self.turn_stop_ns=None
        self.rotation=None;self.rotation_report=None
        self.mapping_status=None;self.mapping_at=0.
        self.segment_started=None;self.mapping_stop_ns=None;self.mapping_wait_at=None;self.last_command_nonzero=False
        self.motion_anchor_ns=None;self.pose_source='slam_aligned'
        self.commands=queue.Queue(maxsize=12);self.stop_event=threading.Event();self.cancel_epoch=0;self.lock=threading.Lock();self.snapshot={}
        latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid,'/map_dynamic',self.on_map,latched)
        self.create_subscription(String,'/front_stop/status',self.on_guard,10)
        self.create_subscription(String,'/mapping_pause/status',self.on_mapping,10)
        self.create_subscription(Float64MultiArray,'/rc_debug',self.on_diag,10)
        self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        self.create_subscription(LaserScan,'/scan_raw',self.raw_scans.add,qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped,'/pose',self.on_slam_pose,10)
        self.trace=NavigationTrace(Path(__file__).resolve().parents[1]/'logs')
        self.create_timer(.1,self.tick)
    def on_map(self,msg):
        if len(msg.data)!=msg.info.width*msg.info.height:return
        self.map_values=np.asarray(msg.data).reshape(msg.info.height,msg.info.width)
        self.map=msg;self.map_at=time.monotonic();self.dirty=True
    def on_guard(self,msg):
        try:self.guard=json.loads(msg.data);self.guard_at=time.monotonic()
        except ValueError:pass
    def on_mapping(self,msg):
        try:self.mapping_status=json.loads(msg.data);self.mapping_at=time.monotonic()
        except ValueError:pass
    def on_diag(self,msg):
        if len(msg.data)>=12:self.diag_at=time.monotonic()
        self.firmware_encoder_mode=msg.data[12] if len(msg.data)>=13 else None
    def on_scan(self,msg):
        self.scan=msg;self.scan_at=time.monotonic();self.scan_queue.append((msg,self.scan_at))
    def on_slam_pose(self,msg):
        p=msg.pose.pose
        values=(p.position.x,p.position.y,p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w)
        if msg.header.frame_id=='map' and all(math.isfinite(v) for v in values):
            self.slam_pose_at=time.monotonic();self.slam_pose_stamp=msg.header.stamp
            q=p.orientation
            self.localized_pose={'x':p.position.x,'y':p.position.y,
                                 'a':math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))}
    def localization_ready(self,allow_prediction=False):
        if allow_prediction:
            # Only an already-started motion can use the held SLAM anchor.
            # Start/preview, post-stop confirmation and arrivals always use new SLAM.
            if (not STOPPED_ONLY_MAPPING or not self.last_command_nonzero or self.segment_started is None or
                    self.mapping_stop_ns is not None or self.motion_anchor_ns is None or
                    self.slam_pose_stamp is None or self.localized_pose is None):
                raise TransformPending('停止後の位置合わせが必要です')
            return
        if self.slam_pose_stamp is None or time.monotonic()-self.slam_pose_at>2.5:
            raise TransformPending('地図との位置合わせの更新を待っています')
        stamp=self.slam_pose_stamp
        age=(self.get_clock().now().nanoseconds-stamp.sec*10**9-stamp.nanosec)*1e-9
        if age<-.1:raise ValueError('地図との位置合わせの時刻が現在より進んでいます')
        if age>2.5:raise TransformPending('地図との位置合わせの更新を待っています')
    def pose_now(self):
        try:tf=self.buffer.lookup_transform('map','base_link',rclpy.time.Time())
        except TransformException as error:
            raise TransformPending('機体の位置情報の到着を待っています') from error
        age=(self.get_clock().now().nanoseconds-tf.header.stamp.sec*1000000000-tf.header.stamp.nanosec)*1e-9
        self.pose_tf_age=age
        if age<-.1:raise ValueError('機体の位置情報の時刻が現在より進んでいるため停止します')
        if age>.5:raise TransformPending('機体の位置情報の更新を待っています')
        return planar_pose(tf.transform)

    def synchronized_scan(self):
        """Newest fresh scan whose transforms have arrived, all at one timestamp.

        Do not block this executor waiting for TF callbacks, and do not substitute
        a different transform time for the scan's actual acquisition time.
        """
        now=time.monotonic();clock=self.get_clock().now().nanoseconds
        for scan,received in reversed(self.scan_queue):
            stamp=(scan.header.stamp.sec,scan.header.stamp.nanosec)
            age=(clock-stamp[0]*1000000000-stamp[1])*1e-9
            if now-received>.5 or not -.1<=age<=.5:continue
            scan_time=rclpy.time.Time.from_msg(scan.header.stamp)
            try:
                laser=self.buffer.lookup_transform('base_link',scan.header.frame_id,scan_time)
                body=self.buffer.lookup_transform('map','base_link',scan_time)
            except TransformException:continue
            if active_model() is not None:
                if self.count_publishers('/scan_raw')!=1:
                    raise ValueError('LiDARの元データ配信が重複または停止しています')
                try:self.raw_scans.ranges_for(scan)
                except RawScanPending:continue
            return scan,stamp,planar_pose(laser.transform),planar_pose(body.transform)
        raise TransformPending('スキャンと同じ時刻の位置情報の到着を待っています')
    def sensor_ready(self):
        now=time.monotonic()
        if (not self.mapping_status or now-self.mapping_at>.5 or
                self.mapping_status.get('settings_id')!=MAPPING_SETTINGS_ID or
                self.mapping_status.get('encoder_enabled') is not USE_ENCODERS):
            raise ValueError('停止時の地図更新処理を確認できません')
        if not self.mapping_status.get('outputs_fresh'):
            raise ValueError('位置予測に必要なESP32・停止出力の通信を確認できません')
        if self.map is None or now-self.map_at>5:raise ValueError('最新の地図を待っています。make upを確認してください')
        if not self.guard or now-self.guard_at>.5:raise ValueError('障害物停止処理の応答がありません')
        require_geometry_match(self.guard)
        if self.guard.get('policy_version')!=POLICY_VERSION:raise ValueError('停止処理と目的地移動の設定を一緒に更新してください')
        if self.guard.get('motion_settings_id')!=MOTION_SETTINGS_ID:raise ValueError('速度・障害物停止の設定が一致しません。reload-motionを実行してください')
        if self.guard['latched']:raise ValueError('異常停止が保持されています。原因確認後にmake releaseを実行してください')
        if self.guard['scan_age_s']>.5 or self.guard['scan_reason'] not in ('clear','front_obstacle'):
            raise ValueError('LiDARのスキャンが正常に取得できません')
        if self.firmware_encoder_mode!=(1. if USE_ENCODERS else 0.):raise ValueError('ESP32とPiのエンコーダー設定が一致していません')
        if now-self.diag_at>.5:raise ValueError('ESP32の通信を確認できません')
        if now-self.scan_at>.5:raise ValueError('最新スキャンがありません')
        if self.count_publishers('/cmd_vel_safe')!=1 or self.count_subscribers('/cmd_vel_safe')<1:
            raise ValueError('停止処理からESP32への接続を確認できません')
    def ready(self,allow_prediction=False):
        now=time.monotonic();self.sensor_ready()
        self.localization_ready(allow_prediction)
        self.pose_source='motion_prediction' if allow_prediction else 'slam_aligned'
        pose=self.pose_now();self.pose=pose
        newest=self.scan.header.stamp
        scan_age=(self.get_clock().now().nanoseconds-newest.sec*1000000000-newest.nanosec)*1e-9
        if not -.1<=scan_age<=.5:raise ValueError('最新スキャンの時刻を確認できません')
        scan,stamp,laser,body=self.synchronized_scan()
        if stamp!=self.live_stamp:
            source_ranges=self.raw_scans.ranges_for(scan) if active_model() is not None else None
            self.live=LiveScan(scan.ranges,scan.angle_min,scan.angle_increment,scan.range_min,scan.range_max,laser,
                               source_ranges=source_ranges)
            self.live_pose=body;self.live_stamp=stamp;self.dirty=True
        if not self.live.healthy:raise ValueError('LiDARの全周データが不足しています')
        if self.dirty and (self.grid is None or now-self.grid_at>=.25):
            self.grid=self.make_grid(pose,self.goal if self.active() else None)
            self.grid_at=now;self.dirty=False
        return pose
    def make_grid(self,pose,goal=None):
        start=(pose['x'],pose['y']);info=message_to_ordereddict(self.map.info)
        wall_state=self.wall_store.get(info);walls=wall_state['walls']
        grid=Grid(info,self.map.data,allow_unknown=True,obstacles=self.live.world_points(self.live_pose),
                  planning_bounds=planning_bounds(start,goal,margin=5.),ignore_obstacles=not OBSTACLE_STOP_ENABLED,
                  forbidden_walls=walls)
        self.wall_revision=wall_state['revision']
        return grid
    def zero(self):
        if self.last_command_nonzero:
            self.mapping_stop_ns=self.get_clock().now().nanoseconds;self.mapping_wait_at=time.monotonic()
        self.last_command_nonzero=False;self.segment_started=None
        self.motion_anchor_ns=None
        self.command_speed=0.;self.speed_at=time.monotonic()
        if self.publisher is not None:self.publisher.publish(Twist())
    def publish_motion(self,cmd):
        if abs(cmd.linear.x)+abs(cmd.angular.z)>1e-9:
            if self.segment_started is None:
                self.segment_started=time.monotonic()
                stamp=getattr(self,'slam_pose_stamp',None)
                self.motion_anchor_ns=stamp.sec*10**9+stamp.nanosec if stamp is not None else None
            self.last_command_nonzero=True
        else:self.zero();return
        self.publisher.publish(cmd)
    def clear_mapping_wait(self):
        self.mapping_stop_ns=None;self.mapping_wait_at=None;self.segment_started=None
        self.motion_anchor_ns=None
    def wait_stopped_alignment(self,now):
        if not STOPPED_ONLY_MAPPING:return False
        if (not CONTINUOUS_LINEAR_DRIVE and self.mapping_stop_ns is None and self.segment_started is not None and
                now-self.segment_started>=DRIVE_SEGMENT_SECONDS):
            self.zero()
        if self.mapping_stop_ns is None:return False
        self.zero();self.sensor_ready()
        self.state='waiting_stopped_alignment';self.message='停止してLiDARと地図の位置を合わせています'
        if now-self.mapping_wait_at>STOP_ALIGNMENT_TIMEOUT_SECONDS:
            raise ValueError('停止後の位置合わせを確認できないため停止を維持します')
        try:pose=self.ready()
        except TransformPending:return True
        barrier=self.mapping_stop_ns+int(STOP_SETTLE_SECONDS*1e9)
        stamp=self.slam_pose_stamp;pose_ns=stamp.sec*10**9+stamp.nanosec
        confirmed=self.localized_pose
        if (self.mapping_status.get('moving') or
                self.mapping_status.get('last_published_scan_ns',0)<barrier or pose_ns<barrier or
                confirmed is None or abs(wrap(pose['a']-confirmed['a']))>math.radians(2.) or
                math.hypot(pose['x']-confirmed['x'],pose['y']-confirmed['y'])>.05*self.distance_scale):return True
        self.clear_mapping_wait()
        # A successful observation tick remains zero. Normal checks resume next tick.
        return True
    def plan_path(self,grid,start,goal,scale=1.,max_distance=MAX_GOAL_DISTANCE):
        return grid.plan(start,goal,max_distance=max_distance*scale+1e-9,
                         max_path_length=MAX_PATH_LENGTH*scale)
    def validate_path_length(self,path):
        if sum(math.dist(a,b) for a,b in zip(path,path[1:]))>MAX_PATH_LENGTH*self.distance_scale+1e-9:
            raise ValueError('経路が長すぎます。近い目的地を指定してください')
        return path
    def finish(self,state,message):
        if self.rotation is not None:
            self.rotation_report=self.rotation.status(time.monotonic());self.rotation=None
        self.turn.reset();self.turn_stop_ns=None
        self.zero();self.state=state;self.message=message
        self.finish_at=time.monotonic()+.7;self.run_id=None;self.lease=None;self.plan=None
    def active(self):return self.publisher is not None and self.finish_at is None
    def dispatch(self,op,body):
        now=time.monotonic()
        if op=='walls':
            if self.publisher is not None:raise ValueError('停止してから仮想壁を編集してください')
            if self.map is None:raise ValueError('map unavailable')
            info=message_to_ordereddict(self.map.info)
            current=self.wall_store.get(info)
            if body.get('map_session',current['map_session'])!=current['map_session'] or body.get('revision',current['revision'])!=current['revision']:
                raise ValueError('地図または仮想壁が更新されています。再読み込みして描き直してください')
            result=self.wall_store.replace(info,body.get('walls'))
            self.plan=None;self.path=[];self.goal=None;self.state='idle';self.message='仮想壁を更新しました。目的地を選んでください'
            self.dirty=True
            return {'ok':True,**result}
        if op=='stop':
            if self.publisher is not None:self.finish('cancelled','移動を中止しました')
            else:self.state='cancelled';self.message='移動を中止しました';self.plan=None
            return {'ok':True}
        if op=='heartbeat':
            if not self.active() or body.get('run_id')!=self.run_id or body.get('lease')!=self.lease:raise ValueError('この移動は終了しています')
            seq=body.get('seq')
            if type(seq) is not int or seq<=self.seq:raise ValueError('古い接続確認です')
            self.seq=seq;self.heartbeat_at=now;return {'ok':True}
        if self.publisher is not None:raise ValueError('移動中です。先に停止してください')
        pose=self.ready()
        if op=='preview':
            if 'rotation_deg' in body:
                if any(k in body for k in ('x','y','distance_m')):raise ValueError('回転角度のみ指定してください')
                rotation=TimedRotation(body['rotation_deg'],MAX_ANGULAR_SPEED)
                self.plan={'id':secrets.token_urlsafe(18),'mode':'timed_rotation','rotation_deg':rotation.degrees,
                           'pose':dict(pose),'created':now,'distance_scale':1.}
                self.rotation=None;self.rotation_report=rotation.status(now)
                self.path=[];self.goal=None;self.distance=0.;self.distance_scale=1.
                self.distance_mode='timed_rotation';self.requested_distance=None
                self.state='planned';self.message='時間指定の回転試験を確認してください（実角度は未校正）'
                return {'ok':True,'plan_id':self.plan['id'],'path':[], 'rotation':self.rotation_report}
            self.rotation=None;self.rotation_report=None
            requested=body.get('distance_m');scale=1.;mode='map'
            if 'distance_m' in body:
                if 'x' in body or 'y' in body:raise ValueError('距離または地図座標のどちらかで指定してください')
                (x,y),scale=forward_goal(pose,requested,MAX_GOAL_DISTANCE,USE_ENCODERS);mode='forward_distance'
            else:x=body.get('x');y=body.get('y')
            if type(x) not in (int,float) or type(y) not in (int,float) or not math.isfinite(x) or not math.isfinite(y):raise ValueError('有効な目的地を指定してください')
            if math.dist((pose['x'],pose['y']),(x,y))>MAX_GOAL_DISTANCE*scale+1e-9:
                raise ValueError(f'現在位置から{MAX_GOAL_DISTANCE:g}m以内の目的地を指定してください')
            self.grid=self.make_grid(pose,(x,y));self.grid_at=now;self.dirty=False
            path=self.plan_path(self.grid,(pose['x'],pose['y']),(x,y),scale)
            self.plan={'id':secrets.token_urlsafe(18),'goal':[x,y],'path':path,'pose':pose,'created':now,
                       'distance_scale':scale,'distance_mode':mode,'requested_distance_m':requested,
                       'wall_revision':getattr(self,'wall_revision',None)}
            self.distance_scale=scale;self.distance_mode=mode;self.requested_distance=requested
            self.distance=math.dist((pose['x'],pose['y']),(x,y))
            self.path=path;self.goal=[x,y];self.state='planned';self.message='経路を確認して「移動開始」を押してください'
            return {'ok':True,'plan_id':self.plan['id'],'goal':[x,y],'path':path,
                    'distance_mode':mode,'requested_distance_m':requested,'distance_scale':scale,
                    'travel_direction':'reverse' if choose_direction(pose,path)<0 else 'forward'}
        if op!='start':raise ValueError('対応していない操作です')
        if not self.plan or body.get('plan_id')!=self.plan['id'] or now-self.plan['created']>30:
            raise ValueError('目的地を選び直してください（経路の有効時間30秒）')
        current_walls=self.wall_store.get(message_to_ordereddict(self.map.info))
        if self.plan.get('mode')!='timed_rotation' and current_walls['revision']!=self.plan.get('wall_revision'):
            raise ValueError('仮想壁が変更されました。経路を確認し直してください')
        self.turn.reset();self.turn_stop_ns=None
        self.clear_mapping_wait();self.last_command_nonzero=False
        old=self.plan['pose']
        scale=self.plan['distance_scale']
        if math.hypot(pose['x']-old['x'],pose['y']-old['y'])>.15*scale or abs(wrap(pose['a']-old['a']))>.2:
            raise ValueError('機体の位置・向きが変わりました。目的地を選び直してください')
        if self.count_publishers('/cmd_vel')!=0:raise ValueError('別の走行コマンドが動いています')
        if self.plan.get('mode')=='timed_rotation':
            rotation=TimedRotation(self.plan['rotation_deg'],MAX_ANGULAR_SPEED)
            live=self.turn_scan_ready()
            if OBSTACLE_STOP_ENABLED and not live.allows(0.,rotation.angular)[0]:
                raise ValueError('旋回に必要な空間を確認できません')
            self.rotation=rotation;self.path=[];self.goal=None;self.distance=0.;self.distance_scale=1.
            self.distance_mode='timed_rotation';self.requested_distance=None;self.travel_direction=1
            self.publisher=self.create_publisher(Twist,'/cmd_vel',10)
            self.started=now;self.heartbeat_at=now;self.seq=-1;self.run_id=secrets.token_urlsafe(18);self.lease=secrets.token_urlsafe(24)
            self.progress_at=now;self.finish_at=None;self.state='starting';self.message='回転試験の接続を確認しています';self.zero()
            return {'ok':True,'run_id':self.run_id,'lease':self.lease,'path':[], 'rotation':rotation.status(now)}
        self.rotation=None;self.rotation_report=None
        self.grid=self.make_grid(pose,self.plan['goal']);self.grid_at=now;self.dirty=False
        self.path=self.plan_path(self.grid,(pose['x'],pose['y']),self.plan['goal'],scale);self.goal=self.plan['goal'];self.index=1
        self.travel_direction=choose_direction(pose,self.path);self.reverse_travelled=0.
        self.arrival_tolerance=arrival_tolerance_map(math.dist((pose['x'],pose['y']),self.goal)/scale,scale)
        self.publisher=self.create_publisher(Twist,'/cmd_vel',10)
        self.started=now;self.heartbeat_at=now;self.seq=-1;self.run_id=secrets.token_urlsafe(18);self.lease=secrets.token_urlsafe(24)
        confirmed=self.localized_pose or pose
        self.previous_pose=pose;self.previous_at=now;self.progress_at=now;self.progress_pose=confirmed
        self.previous_confirmed_pose=confirmed
        self.wait_at=None;self.path_wait_at=None;self.finish_at=None;self.state='starting';self.message='接続を確認しています';self.zero()
        self.transform_wait_at=None
        return {'ok':True,'run_id':self.run_id,'lease':self.lease,'path':self.path}
    def rotation_clear(self):
        return self.motion_allowed(0,MAX_ANGULAR_SPEED,self.pose)[0]

    def motion_allowed(self,linear,angular,pose):
        if not OBSTACLE_STOP_ENABLED:
            return (True,'obstacle_stop_disabled') if self.live and self.live.healthy else (False,'insufficient_scan')
        # Do not start forward motion that the independent stop guard would reject.
        def guard_space(x,y):
            return (self.map is not None and self.live_pose is not None
                    and time.monotonic()-self.map_at<=5
                    and guard_map_free(self.map.info,self.map_values,self.live_pose,x,y))
        @lru_cache(maxsize=1)
        def post_gap_free():
            return (self.map is not None and self.live_pose is not None
                    and time.monotonic()-self.map_at<=5
                    and swept_protection_known_free(self.map.info,self.map_values,self.live_pose,linear))
        clear,reason=self.live.direction_clear(linear,known_free=guard_space,post_gap_free=post_gap_free)
        if not clear:return False,reason
        # The planner still checks its own map and the complete swept footprint.
        c,s=math.cos(pose['a']),math.sin(pose['a'])
        def known_free(x,y):
            return self.grid.observed_free((pose['x']+c*x-s*y,pose['y']+s*x+c*y))
        return self.live.allows(linear,angular,known_free=known_free,post_gap_free=post_gap_free)

    def wait_obstacle(self,now,message):
        if self.wait_at is None:self.wait_at=now
        self.state='waiting_obstacle';self.message=message
        self.zero()
    def turn_scan_ready(self):
        """Fresh body-frame scan, independent of map alignment during a pulse."""
        self.sensor_ready();clock=self.get_clock().now().nanoseconds;now=time.monotonic()
        if active_model() is not None and self.count_publishers('/scan_raw')!=1:
            raise ValueError('LiDARの元データ配信が重複または停止しています')
        for scan,received in reversed(self.scan_queue):
            stamp=scan.header.stamp;age=(clock-stamp.sec*10**9-stamp.nanosec)*1e-9
            if now-received>.5 or not -.1<=age<=.5:continue
            try:
                laser=self.buffer.lookup_transform('base_link',scan.header.frame_id,rclpy.time.Time.from_msg(stamp))
                source=self.raw_scans.ranges_for(scan) if active_model() is not None else None
            except (TransformException,RawScanPending):continue
            live=LiveScan(scan.ranges,scan.angle_min,scan.angle_increment,scan.range_min,scan.range_max,
                          planar_pose(laser.transform),source_ranges=source)
            if not live.healthy:raise ValueError('LiDARの全周データが不足しています')
            return live
        raise TransformPending('旋回中のスキャンと機体形状の対応を待っています')
    def control_turn(self,now):
        """Timed coarse/fine pulses; only post-stop SLAM can authorize the next."""
        self.sensor_ready()
        angular=self.turn.command(now)
        if self.turn.phase in ('coarse','fine'):
            try:live=self.turn_scan_ready()
            except TransformPending:
                self.zero();self.turn.interrupt(now);self.turn_stop_ns=self.get_clock().now().nanoseconds
                self.state='turn_settling';self.message='停止して最新のスキャンを確認しています';return
            allowed,why=live.allows(0.,angular) if OBSTACLE_STOP_ENABLED else (True,'obstacle_stop_disabled')
            if not allowed:
                self.zero();self.turn.interrupt(now);self.turn_stop_ns=self.get_clock().now().nanoseconds
                self.state='waiting_obstacle';self.message='旋回中の障害物のため停止中：'+why;return
            if time.monotonic()-now>.2:
                self.zero();self.turn.interrupt(time.monotonic());self.turn_stop_ns=self.get_clock().now().nanoseconds
                self.state='turn_settling';self.message='停止して最新のスキャンを確認しています';return
            cmd=Twist();cmd.angular.z=angular;self.publish_motion(cmd)
            self.command_speed=0.;self.speed_at=now;self.turn_stop_ns=None
            self.state='turn_coarse' if self.turn.phase=='coarse' else 'turn_fine'
            self.message='目標方向へ大まかに旋回しています' if self.turn.phase=='coarse' else '短い旋回で向きを微調整しています'
            return
        self.zero();self.state='turn_settling';self.message='停止してLiDARとの位置合わせを確認しています'
        if self.turn_stop_ns is None:self.turn_stop_ns=self.get_clock().now().nanoseconds
        if not self.turn.can_observe(now):return
        try:pose=self.ready()
        except TransformPending:return
        stamp=self.slam_pose_stamp;slam_ns=stamp.sec*10**9+stamp.nanosec
        barrier=self.turn_stop_ns+int(TURN_SETTINGS['settle_seconds']*10**9)
        scan_ns=self.live_stamp[0]*10**9+self.live_stamp[1] if self.live_stamp else 0
        # A newly stamped TF of an old SLAM result must not resume motion.
        if slam_ns<barrier or scan_ns<barrier:return
        if self.get_clock().now().nanoseconds-slam_ns>int(TURN_SETTINGS['observation_max_age_seconds']*10**9):return
        confirmed=self.localized_pose
        if abs(wrap(pose['a']-confirmed['a']))>math.radians(2.):return
        if math.hypot(pose['x']-confirmed['x'],pose['y']-confirmed['y'])>.05*self.distance_scale:return
        anchor=self.turn_anchor
        if math.hypot(pose['x']-anchor['x'],pose['y']-anchor['y'])>TURN_SETTINGS['max_position_shift_m']*self.distance_scale:
            raise ValueError('旋回後の位置が大きく変化したため停止しました。地図との一致を確認してください')
        error=bearing_error(pose,self.turn_target)
        self.turn.observe(error,pose['a'],time.monotonic())
        self.clear_mapping_wait()
        self.previous_pose=pose;self.previous_at=now;self.previous_confirmed_pose=confirmed
        self.progress_at=now;self.progress_pose=confirmed;self.turn_anchor=dict(pose);self.turn_stop_ns=None
        if not self.turn.active():
            self.state='moving';self.message='LiDARで目標方向への向きを確認しました'
        # Even when another pulse is planned, this observation tick stays zero.
    def control(self):
        if not self.active():return
        now=time.monotonic()
        if now-self.heartbeat_at>(10 if self.seq<0 else 2):raise ValueError('画面との接続が途切れたため停止しました')
        if now-self.started>MAX_GOAL_TIME:raise ValueError(f'移動時間の上限（{MAX_GOAL_TIME:g}秒）に達しました')
        if self.rotation is None and self.plan and (self.map is None or
                self.wall_store.get(message_to_ordereddict(self.map.info))['revision']!=self.plan.get('wall_revision')):
            raise ValueError('地図または仮想壁が変わったため停止しました')
        if self.seq<0:
            self.zero();self.message='画面からの接続確認を待っています';return
        if self.count_publishers('/cmd_vel')!=1:raise ValueError('別の速度指令を検知したため停止しました')
        if now-self.started<.7:
            self.zero();return
        if self.publisher.get_subscription_count()!=1:raise ValueError('速度指令の接続先を確認できません')
        if self.rotation is not None:
            live=self.turn_scan_ready()
            if OBSTACLE_STOP_ENABLED and not live.allows(0.,self.rotation.angular)[0]:
                raise ValueError('旋回中の障害物のため回転試験を停止しました')
            checked=time.monotonic()
            if checked-now>.2:raise ValueError('回転試験のセンサー確認が遅延したため停止しました')
            angular=self.rotation.command(checked)
            if not angular:
                self.finish('rotation_complete','一周分の指令時間が終了しました。実際の角度を確認してください');return
            cmd=Twist();cmd.angular.z=angular;self.publish_motion(cmd)
            self.command_speed=0.;self.speed_at=checked;self.state='rotating_timed'
            self.message='時間指定で旋回しています（実角度は未校正）'
            return
        if self.turn.active():
            self.control_turn(now);return
        if self.wait_stopped_alignment(now):return
        predicting=STOPPED_ONLY_MAPPING and self.last_command_nonzero and self.segment_started is not None
        try:pose=self.ready(allow_prediction=predicting)
        except TransformPending:
            if getattr(self,'transform_wait_at',None) is None:self.transform_wait_at=now
            self.zero();self.state='waiting_transform';self.message='位置情報の時刻を合わせています。確認できると再開します'
            if now-self.transform_wait_at>.5:raise ValueError('スキャンに対応する位置情報が届かないため停止しました')
            return
        self.transform_wait_at=None
        prev=self.previous_pose
        if math.hypot(pose['x']-prev['x'],pose['y']-prev['y'])>.3*self.distance_scale or abs(wrap(pose['a']-prev['a']))>.3:
            raise ValueError('位置・向きが大きく変化したため停止しました。地図との一致を確認してください')
        direction=getattr(self,'travel_direction',1)
        if not REVERSE_ENABLED:
            direction=1;self.travel_direction=1
        # While SLAM is paused, progress is provisional PWM/time odometry.
        # The accepted SLAM pose is used again only after a real stop/alignment.
        confirmed=pose if predicting else (getattr(self,'localized_pose',None) or pose)
        previous_confirmed=getattr(self,'previous_confirmed_pose',prev)
        if direction<0:
            self.reverse_travelled=getattr(self,'reverse_travelled',0.)+math.hypot(confirmed['x']-previous_confirmed['x'],confirmed['y']-previous_confirmed['y'])
            if self.reverse_travelled>REVERSE_DISTANCE+.01:
                raise ValueError(f'後退の移動上限{REVERSE_DISTANCE*100:.0f}cmに達したため停止しました。目的地を確認してください')
        self.previous_pose=pose;self.previous_at=now
        self.previous_confirmed_pose=confirmed
        self.distance=math.dist((pose['x'],pose['y']),self.goal)
        tolerance=getattr(self,'arrival_tolerance',.12)
        if self.distance<=tolerance:
            if STOPPED_ONLY_MAPPING and self.segment_started is not None:
                self.zero();self.state='waiting_stopped_alignment';self.message='停止後の位置を確認しています';return
            self.finish('arrived','目的地に到着しました');return
        if math.hypot(confirmed['x']-self.progress_pose['x'],confirmed['y']-self.progress_pose['y'])>.04*self.distance_scale or abs(wrap(confirmed['a']-self.progress_pose['a']))>.08:
            self.progress_at=now;self.progress_pose=confirmed
        if now-self.progress_at>=STALL_TIMEOUT:
            reason=self.message if self.state=='waiting_obstacle' else '移動の進みが確認できません'
            self.finish('error',f'{reason}。{STALL_TIMEOUT:g}秒間進めないため移動を終了しました');return
        self.state='moving';self.message='予測位置で移動中。停止後に地図と照合します' if predicting else '目的地へ移動中'
        pos=(pose['x'],pose['y'])
        if direction<0 and not self.grid.segment(pos,self.goal):
            self.wait_obstacle(now,'後退経路が塞がれています。空きを確認できると再開します');return
        # A cleared obstacle must not leave the robot committed to an obsolete
        # detour. Rejoin the exact direct line once both map and live hits allow.
        goal_heading=wrap(math.atan2(self.goal[1]-pos[1],self.goal[0]-pos[0])-pose['a'])
        if (len(self.path)>2 and self.grid.segment(pos,self.goal) and
                not route_obstacle(self.live.points,goal_heading,min(AVOID_DISTANCE,self.distance))):
            self.path=[list(pos),list(self.goal)];self.index=1
        target=self.path[self.index]
        target_heading=wrap(math.atan2(target[1]-pos[1],target[0]-pos[0])-pose['a'])
        # Early avoidance uses the route corridor, so nearby parallel walls do
        # not cause needless detours. Never avoid a return beyond the target.
        ahead=route_obstacle(self.live.points,target_heading,min(AVOID_DISTANCE,math.dist(pos,target)))
        corner_blocked=(self.index<len(self.path)-1 and math.dist(pos,target)<.04 and
                        not self.grid.segment(pos,self.path[self.index+1]))
        if direction>0 and (ahead or corner_blocked or not self.grid.segment(pos,target)):
            if now-getattr(self,'replan_at',0)<1:
                self.wait_obstacle(now,'前方2mの迂回経路を確認中');return
            self.replan_at=now
            self.zero()
            try:
                path=self.plan_path(self.grid,pos,self.goal,self.distance_scale,max_distance=MAX_PATH_LENGTH)
                next_target=path[1]
                angle=wrap(math.atan2(next_target[1]-pos[1],next_target[0]-pos[0])-pose['a'])
                if route_obstacle(self.live.points,angle,min(AVOID_DISTANCE,math.dist(pos,next_target))):
                    path=avoidance_path(pose,self.goal,self.grid,self.live.points,
                                        lookahead=min(AVOID_DISTANCE,self.distance))
                self.path=self.validate_path_length(path);self.index=1
                self.message='前方の障害物を避ける経路へ向かっています'
            except ValueError:
                self.wait_obstacle(now,'前方の障害物を避ける空間を確認できないため停止中');return
        try:linear,angular,self.index,arrived=follow(pose,self.path,self.index,self.grid,MAX_LINEAR_SPEED,direction,tolerance)
        except ValueError:
            if not hasattr(self,'path_wait_at') or self.path_wait_at is None:self.path_wait_at=now
            self.state='waiting_path';self.message='通れる経路を確認中';self.zero()
            if now-getattr(self,'replan_at',0)>2:
                self.replan_at=now
                try:self.path=self.plan_path(self.grid,(pose['x'],pose['y']),self.goal,self.distance_scale,max_distance=MAX_PATH_LENGTH);self.index=1
                except ValueError:pass
            return
        self.path_wait_at=None
        # The corridor checks above handle observed obstacles and blocked map routes.
        # A failed motion check can also mean incomplete observations. Keep the
        # path in that case and retry the same direction with a newer scan.
        if linear>0:
            forward_ok,forward_reason=self.motion_allowed(max(linear,MIN_LINEAR_SPEED),0,pose)
            if not forward_ok:
                if forward_reason in ('travel_direction_unobserved','進行方向の空間をスキャンで確認できません'):
                    message='前進方向にLiDARで確認できない範囲があるため停止中'
                elif forward_reason=='insufficient_scan':
                    message='最新のLiDARスキャンを待っています'
                else:
                    message='接触を避けるため停止中：'+forward_reason
                self.wait_obstacle(now,message);return
        target=self.path[self.index]
        error=wrap(math.atan2(target[1]-pos[1],target[0]-pos[0])-pose['a']+(math.pi if direction<0 else 0.))
        if abs(linear)<1e-9 and abs(angular)>1e-9:
            _,angular,_=turn_profile(error,MAX_ANGULAR_SPEED)
        if TURN_SETTINGS['enabled'] and abs(error)>TURN_IN_PLACE_THRESHOLD_RAD and abs(linear)<1e-9:
            self.zero();self.turn_target=tuple(target);self.turn_anchor=dict(pose);self.turn_stop_ns=None
            self.turn.start(error,pose['a'],now,MAX_ANGULAR_SPEED)
            self.control_turn(now);return
        limit=speed_limit(self.live,error,angular,math.dist(pos,target),self.distance)
        if direction<0:limit=min(limit,REVERSE_SPEED)
        linear=ramp_speed(math.copysign(min(abs(linear),limit),linear),getattr(self,'command_speed',0.),
                          now-getattr(self,'speed_at',now-.1))
        allowed,why=self.motion_allowed(linear,angular,pose)
        if not allowed:
            self.wait_obstacle(now,'接触を避けるため停止中：'+why);return
        # Planning can consume the scan/pose freshness budget. Leave the
        # publisher at zero until the next tick obtains current observations.
        if (abs(linear)>1e-6 or abs(angular)>1e-6) and time.monotonic()-now>.2:
            self.zero();self.state='waiting_observation'
            self.message='経路計算後の最新スキャンと位置情報を確認しています';return
        self.wait_at=None
        if abs(angular)>.05:self.message='障害物と周囲を確認しながら向きを合わせています'
        elif linear<0:self.message='後方50cmの空きを確認して後退中'
        elif linear>MIN_LINEAR_SPEED:self.message='周囲の空間を確認して直進中'
        self.command_speed=linear;self.speed_at=now
        cmd=Twist();cmd.linear.x=linear;cmd.angular.z=angular;self.publish_motion(cmd)
    def tick(self):
        if self.stop_event.is_set():
            self.stop_event.clear();self.dispatch('stop',{})
        for _ in range(4):
            try:op,body,created,epoch,reply,event=self.commands.get_nowait()
            except queue.Empty:break
            try:
                if epoch!=self.cancel_epoch:raise ValueError('停止操作により取り消されました')
                if time.monotonic()-created>1.5 and op!='stop':raise ValueError('操作が遅延しました。もう一度操作してください')
                reply.update(self.dispatch(op,body))
            except (ValueError,TransformException,TransformPending) as error:reply.update(ok=False,error=str(error))
            except Exception as error:
                if self.publisher is not None:self.finish('error','処理エラーのため停止しました')
                self.get_logger().error(str(error));reply.update(ok=False,error='移動処理を確認してください')
            event.set()
        if self.stop_event.is_set():
            self.stop_event.clear();self.dispatch('stop',{})
        if self.active():
            try:self.control()
            except Exception as error:self.finish('error',str(error))
        elif self.publisher is not None:
            self.zero()
            if time.monotonic()>=self.finish_at:
                self.destroy_publisher(self.publisher);self.publisher=None;self.finish_at=None
        else:
            try:self.pose=self.pose_now()
            except (TransformException,TransformPending):self.pose=None
            except ValueError:self.pose=None
        with self.lock:
            self.snapshot={'state':self.state,'message':self.message if OBSTACLE_STOP_ENABLED else '障害物停止OFF / '+self.message,'active':self.active(),
                           'goal':self.goal,'path':self.path,'pose':self.pose,
                           'distance_m':self.distance/self.distance_scale if self.distance is not None else None,
                           'map_distance_m':self.distance,'distance_mode':self.distance_mode,
                           'distance_scale':self.distance_scale,'requested_distance_m':self.requested_distance,
                           'provisional_distance_correction':distance_settings_status(USE_ENCODERS),
                           'turn_phase':self.turn.phase,'turn_error_deg':math.degrees(self.turn.error) if self.turn.error is not None else None,
                           'turn_speed_profile':self.turn.speed_profile,
                           'fast_turn_threshold_deg':TURN_SETTINGS['fast_threshold_deg'],
                           'fast_turn_angular_speed_rad_s':TURN_SETTINGS['fast_angular_speed'],
                           'slow_turn_angular_speed_rad_s':TURN_SETTINGS['slow_angular_speed'],
                           'turn_settings_id':TURN_SETTINGS_ID,'staged_turn_enabled':TURN_SETTINGS['enabled'],
                           'timed_rotation':self.rotation.status(time.monotonic()) if self.rotation is not None else self.rotation_report,
                           'stopped_only_mapping':STOPPED_ONLY_MAPPING,'mapping_settings_id':MAPPING_SETTINGS_ID,
                           'drive_segment_seconds':DRIVE_SEGMENT_SECONDS,'mapping_pause':self.mapping_status,
                           'drive_periodic_alignment_enabled':not CONTINUOUS_LINEAR_DRIVE,'pose_source':self.pose_source,
                           'continuous_linear_drive':CONTINUOUS_LINEAR_DRIVE,'drive_settings_id':DRIVE_SETTINGS_ID,
                           'turn_rate_calibrated':TURN_SETTINGS['rate_calibrated'],
                           'coarse_estimated_turn_deg_s':TURN_SETTINGS['coarse_estimated_deg_s'],
                           'fine_estimated_turn_deg_s':TURN_SETTINGS['fine_estimated_deg_s'],
                           'run_id':self.run_id,'updated_at':time.time(),'map_fresh':time.monotonic()-self.map_at<5,
                           'guard_fresh':time.monotonic()-self.guard_at<.5}
            self.snapshot.update(geometry_settings_id=GEOMETRY_SETTINGS_ID,robot_radius_m=GEOMETRY.cylinder_radius,
                                 geometry_settings_match=bool(self.guard and self.guard.get('geometry_settings_id')==GEOMETRY_SETTINGS_ID),
                                 policy_version=POLICY_VERSION,obstacle_stop_enabled=OBSTACLE_STOP_ENABLED,motion_settings_id=MOTION_SETTINGS_ID,
                                 motion_settings_match=bool(self.guard and self.guard.get('motion_settings_id')==MOTION_SETTINGS_ID),
                                 encoder_enabled=USE_ENCODERS,motor_control=MOTOR_CONTROL,front_limit_m=GEOMETRY.front_limit,other_limit_m=GEOMETRY.other_limit,
                                 turn_radius_m=GEOMETRY.turn_radius,allow_unknown=True,geometry=GEOMETRY.shape,
                                 max_angular_speed_rad_s=MAX_ANGULAR_SPEED,
                                 scan_health_source=getattr(self.live,'health_source',None),
                                 filtered_scan_healthy=getattr(self.live,'filtered_healthy',False),
                                 masked_return_count=getattr(self.live,'masked_return_count',0),
                                 min_turn_angular_speed_rad_s=MIN_TURN_ANGULAR_SPEED,
                                 turn_in_place_threshold_rad=TURN_IN_PLACE_THRESHOLD_RAD,heading_tolerance_rad=HEADING_TOLERANCE_RAD,
                                 max_linear_speed_mps=MAX_LINEAR_SPEED,avoid_distance_m=AVOID_DISTANCE,
                                 min_linear_speed_mps=MIN_LINEAR_SPEED,max_goal_distance_m=MAX_GOAL_DISTANCE,
                                 max_path_length_m=MAX_PATH_LENGTH,max_goal_time_s=MAX_GOAL_TIME,
                                 stall_timeout_s=STALL_TIMEOUT,no_progress_s=max(0.,time.monotonic()-self.progress_at) if self.active() else 0.,
                                 requested_linear_mps=getattr(self,'command_speed',0.),
                                 rear_limit_m=GEOMETRY.rear_limit,reverse_limit_m=REVERSE_DISTANCE if REVERSE_ENABLED else 0.,
                                 reverse_enabled=REVERSE_ENABLED,
                                 travel_direction='reverse' if getattr(self,'travel_direction',1)<0 else 'forward',
                                 pose_tf_age_s=self.pose_tf_age,slam_pose_received_age_s=time.monotonic()-self.slam_pose_at)
        self.trace.record(self.snapshot,self.guard,self.live,self.live_stamp)


def serve(node,port):
    class Handler(BaseHTTPRequestHandler):
        protocol_version='HTTP/1.1'
        def response(self,obj,status=200):
            data=json.dumps(obj,allow_nan=False).encode();self.send_response(status)
            self.send_header('Content-Type','application/json');self.send_header('Cache-Control','no-store')
            self.send_header('Content-Length',str(len(data)));self.end_headers();self.wfile.write(data)
        def do_GET(self):
            if self.path=='/walls':
                if node.map is None:self.response({'error':'map unavailable'},503);return
                try:self.response(node.wall_store.get(message_to_ordereddict(node.map.info)))
                except ValueError as e:self.response({'error':str(e)},503)
                return
            if self.path!='/status':self.response({'error':'not found'},404);return
            with node.lock:state=copy.deepcopy(node.snapshot)
            self.response(state)
        def do_POST(self):
            op=self.path.lstrip('/')
            if op=='walls':
                try:
                    if self.headers.get('Origin') or self.headers.get('Content-Type','').split(';')[0]!='application/json':raise ValueError('Unsupported request')
                    size=int(self.headers.get('Content-Length','0'))
                    if not 0<size<65536:raise ValueError('Invalid body')
                    body=json.loads(self.rfile.read(size))
                    if not isinstance(body,dict) or 'walls' not in body or set(body)-{'walls','map_session','revision'}:raise ValueError('Invalid body')
                    reply={};event=threading.Event();node.commands.put_nowait(('walls',body,time.monotonic(),node.cancel_epoch,reply,event))
                    if not event.wait(2):self.response({'ok':False,'error':'処理の応答がありません'},503);return
                    self.response(reply,200 if reply.get('ok') else 409)
                except (ValueError,queue.Full) as e:self.response({'ok':False,'error':str(e)},400)
                return
            if op not in ('preview','start','stop','heartbeat'):self.response({'error':'not found'},404);return
            try:
                if self.headers.get('Origin') or self.headers.get('Content-Type','').split(';')[0]!='application/json':raise ValueError('Unsupported request')
                size=int(self.headers.get('Content-Length','0'))
                if not 0<size<8192:raise ValueError('Invalid body')
                body=json.loads(self.rfile.read(size))
                if not isinstance(body,dict):raise ValueError('Invalid body')
                if op=='stop':node.cancel_epoch+=1;node.stop_event.set();self.response({'ok':True});return
                reply={};event=threading.Event();node.commands.put_nowait((op,body,time.monotonic(),node.cancel_epoch,reply,event))
                if not event.wait(2):self.response({'ok':False,'error':'処理の応答がありません'},503);return
                self.response(reply,200 if reply.get('ok') else 409)
            except (ValueError,queue.Full):self.response({'ok':False,'error':'操作を受け付けられません'},400)
        def log_message(self,*args):pass
    server=ThreadingHTTPServer(('127.0.0.1',port),Handler);server.daemon_threads=True
    return server

def main():
    import argparse
    parser=argparse.ArgumentParser();parser.add_argument('--port',type=int,default=8767);args=parser.parse_args()
    rclpy.init();node=PinNavigation();server=serve(node,args.port)
    threading.Thread(target=server.serve_forever,daemon=True).start()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    except Exception:
        if rclpy.ok():raise
    finally:
        if rclpy.ok():node.zero()
        node.destroy_node();server.shutdown()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
