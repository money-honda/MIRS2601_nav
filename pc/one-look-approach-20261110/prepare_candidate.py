from pathlib import Path
import hashlib,json,difflib,shutil
HERE=Path(__file__).resolve().parent
name='tools/camera_approach/camera_lidar_navigation.py'
original=(HERE/'current'/name).read_text(encoding='utf-8')
s=original.replace('from local_approach_settings import ApproachSettings,TurnPulse',
    'from local_approach_settings import ApproachSettings,TurnPulse\nfrom one_look_track import SurfaceTrack\nfrom camera_identity_approach.recognition_settings import SETTINGS as RECOGNITION')
s=s.replace('self.range_details=None;self.publisher=None;', 'self.one_look=None;self.range_details=None;self.publisher=None;')
s=s.replace("self.sequences[target.source]=target.seq;self.target=target;self.body_box=data.get('body_bbox_xyxy')",
    "self.sequences[target.source]=target.seq;self.target=target;self.body_box=data.get('body_bbox_xyxy')\n            if self.armed and self.one_look is not None:self.one_look.context(target.source,target.person_id)")
s=s.replace("if self.target is None or self.visual is None:raise ValueError('選択した人物の情報がありません')",
    "if self.one_look is not None:\n            if self.target is None:raise ValueError('No selected target')\n            self.one_look.context(self.target.source,self.target.person_id)\n            return 0.,self.one_look.image_error(self.config)\n        if self.target is None or self.visual is None:raise ValueError('選択した人物の情報がありません')")
a=s.index('    def preview(self,request,response):');b=s.index('    def start(self,request,response):',a)
s=s[:a]+'''    def preview(self,request,response):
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
    def control_one_look(self):
        self.sensors_ready();self.person();now=self.clock()
        if self.motion_active and time.monotonic()-self.started>=self.settings.max_duration_s:
            self.finish('timeout',f'{self.settings.max_duration_s:g}秒の上限で停止しました');return
        if not self.motion_active and now-self.one_look.created>5.:
            raise ValueError('Initial look expired; confirm the target again')
        for scan,received in reversed(self.scans):
            stamp=scan.header.stamp.sec+scan.header.stamp.nanosec*1e-9
            if time.monotonic()-received>.5 or not -.1<=now-stamp<=.5:continue
            if self.one_look.last_stamp is not None and stamp<self.one_look.last_stamp:continue
            try:live,laser=self.verified_scan(scan)
            except (TransformException,RawScanPending):continue
            detail=self.one_look.update(live.points,stamp,now,*self.output)
            self.live=live;self.lidar_stamp=stamp;self.lidar_range=detail['distance_m'];self.range_details=detail
            break
        else:raise ValueError('Fresh verified LiDAR tracking data unavailable')
        if self.lidar_range<=self.settings.stop_distance_m:
            self.finish('arrived' if self.motion_active else 'at_standoff','LiDARの停止距離に達しました');return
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
''' +s[b:]
s=s.replace("if self.lidar_stamp is None or self.clock()-self.lidar_stamp>.3:","if self.one_look is not None and self.clock()-self.one_look.created>5.:raise ValueError('Initial look expired')\n            if self.lidar_stamp is None or self.clock()-self.lidar_stamp>.3:")
s=s.replace('        self.sensors_ready();width,error=self.person()',
    '        if self.one_look is not None:self.control_one_look();return\n        self.sensors_ready();width,error=self.person()')
s=s.replace('    def person(self):\n',"    def person(self):\n        if self.count_publishers('/person_target')!=1:raise ValueError('人物情報の配信元を確認できません')\n")
s=s.replace("person_id=self.visual.person_id if self.visual else None,distance_m=self.lidar_range,",
    "person_id=self.one_look.person_id if self.one_look else self.visual.person_id if self.visual else None,distance_m=self.lidar_range,\n            one_look=self.one_look.status(self.clock()) if self.one_look else None,")
compile(s,name,'exec')
directory=HERE/'candidate/tools/camera_approach';directory.mkdir(parents=True,exist_ok=True)
(directory/'camera_lidar_navigation.py').write_text(s,encoding='utf-8',newline='\n')
shutil.copyfile(HERE/'one_look_track.py',directory/'one_look_track.py')
manifest={'before':{name:hashlib.sha256((HERE/'current'/name).read_bytes()).hexdigest()},'candidate':{}}
for p in directory.glob('*.py'):manifest['candidate'][p.relative_to(HERE/'candidate').as_posix()]=hashlib.sha256(p.read_bytes()).hexdigest()
(HERE/'manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
(HERE/'changes.patch').write_text(''.join(difflib.unified_diff(original.splitlines(True),s.splitlines(True),fromfile=name+'.before',tofile=name)),encoding='utf-8')
print('Prepared one-look controller; no motion')
